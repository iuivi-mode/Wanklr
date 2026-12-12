/*
  MIU Player //  POR MODMO INVIERNO 2026
  Raspberry Pi Pico (RP2040, core earlephilhower)
    Core 0: SD + audio (WAV reversible / MP3)
    Core 1: encoder (ISR) + botones + TFT + PWM backlight + lectura batería
*/
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <stdarg.h>
#include <new>
#include <AudioFileSourceSD.h>
#include <AudioGeneratorMP3.h>
#include <AudioOutputI2S.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <pico/mutex.h>

// ---------- Depuración (pon 1 para activar) ----------
#define DEBUG_ENC 0   // imprime las cuentas crudas del encoder: gira UN clic y mira cuántas suma
#define DEBUG_REV 0   // imprime cada segundo: loop() más lento, seek más lento, underruns

// ---------- Pines ----------
constexpr int SD_CS = 13, SD_SCK = 10, SD_MOSI = 11, SD_MISO = 12;
constexpr uint32_t SD_MHZ = 25;   // SD.begin() por defecto usa 4 MHz. Cada seek hacia atrás lee la FAT: a 25 MHz es ~6x más rápido.
                                  // Si con cables largos hay errores de lectura, bájalo a 16 o 12.
constexpr int I2S_BCLK = 7, I2S_LRCK = 8, I2S_DATA = 6;
constexpr int ENC_A = 14, ENC_B = 15, ENC_SW = 22;

constexpr int REV = 5;
constexpr int SIG = 9;

#define TFT_CS   17
#define TFT_DC   16
#define TFT_RST  20
#define TFT_SCK  18
#define TFT_MOSI 19
constexpr int TFT_BL  = 21;     // pin LED / backlight de la TFT (PWM)
constexpr int BAT_ADC = 26;     // GPIO26 (ADC0): divisor resistivo desde batería Li-Ion (TP4056)

// Divisor de batería: R1 (BATT+ a GPIO26) = 200k, R2 (GPIO26 a GND) = 300k
// factor = (R1+R2)/R2 = 500/300 = 1.6667  ->  4.2V en la pila = 2.52V en el pin
constexpr float BAT_DIV_FACTOR = (200.0f + 300.0f) / 300.0f;
// Calibración fina: BAT_CAL = (voltaje real con multímetro) / (voltaje que muestra CELL en TOOLS)
constexpr float BAT_CAL = 1.000f;
constexpr float VREF_ADC       = 3.30f;
constexpr float VBATT_MIN      = 2.90f;
constexpr float VBATT_MAX      = 3.20f;

// ---------- Mini-loop: divisiones como fracción de COMPÁS (4 tiempos) ----------
// 1/16T = tresillo de semicorchea = 3 notas en el lugar de 2 de 1/16  ->  1/24 de compás
constexpr int LOOP_DIVS = 15;
constexpr int LOOP_DEN[LOOP_DIVS] = {1, 2, 4, 6, 8, 12, 16, 24, 32, 64, 128,254,512,1024,2048};
const char *const LOOP_TXT[LOOP_DIVS] = {"1/1", "1/2", "1/4","1/4t","1/8t", "1/8", "1/16", "1/16T", "1/32", "1/64", "1/128","1/254","1/512","1/1024","1/2048"};
// Ventana aplicada a los bordes del mini-loop (de-click / grano): 0 = sin ventana
const char *const WIN_TXT[4] = {"OFF", "HANN", "WELC", "BLKH"};
const char *const WIN_NOM[4] = {"OFF", "HANN", "WELCH", "BLACKMAN-H"};
// Scan granular del loop: cuánto avanza el grano por cada vuelta, como 1/N de la longitud del grano
constexpr int SCAN_N = 7;
constexpr int SCAN_DEN[SCAN_N] = {64, 32, 16, 8, 4, 2, 1};   // 1/1 = el scan avanza a velocidad normal (1x)
constexpr int BPM_MIN = 200, BPM_MAX = 2500;   // en décimas de BPM (40.0 .. 250.0)

Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

// =====================================================
//  Sincronización Core 0 (Audio) <-> Core 1 (UI/Encoder)
// =====================================================
auto_init_mutex(estadoMtx);

struct EstadoAudio {
  bool listo = false;
  bool pausado = false;
  bool tieneWav = false;
  bool enReversa = false;
  uint32_t rateActual = 48000;
  float progreso = 0.0f;
  uint32_t seg = 0;
  uint32_t segTotal = 0;
  int32_t frameActual = 0;
  int32_t totalFrames = 0;
  int trackActual = 0;
  bool loopActivo = false;
  bool analizando = false;
  int anPct = 0;
  int anRestan = 0;
  int32_t loopIni = 0;
  int32_t loopFin = 0;
};

EstadoAudio estadoAudio;

// Comandos Core 1 -> Core 0
volatile int cmdReproducirIdx = -1;
volatile int8_t cmdPausa = -1;       // -1: nada, 0: play, 1: pause, 2: toggle
volatile int8_t cmdReversa = -1;     // -1: nada, 0: off, 1: on
volatile int cmdVelCent = -1;        // >= 0 nueva velocidad
volatile int cmdVolCent = -1;        // >= 0 nuevo volumen
volatile int cmdSeekMil = -1;        // 0..1000 posición destino (scrubbing)
volatile int32_t cmdSeekFrame = -1;  // >= 0 frame destino exacto (cue points)
volatile int8_t cmdLoop = -1;        // -1: nada, 0: loop off, 1: loop on / re-disparar
volatile int cmdLoopBpm10 = 1200;    // BPM x10 con el que se calcula la longitud
volatile int cmdLoopDiv = 4;         // índice en LOOP_DEN[]
volatile bool cmdFx = false;         // true: Core 0 relee fxBits / fxHold / fxWin* y los aplica
volatile int cmdAnalizar = -1;       // -1 nada, >= 0 analizar esa pista, -2 analizar todas las pendientes
volatile int cmdBpmIdx = -1;         // pista cuyo BPM editado a mano hay que guardar en el .txt
volatile int cmdBpmVal = 0;          // ... y su valor (x10)
volatile int32_t cmdScrubVinylFrame = -1;   // >= 0: entra en modo scratch en ese frame
volatile int32_t cmdScratchVelQ = 0;        // velocidad objetivo del plato, Q16 (65536 = 1.0x, negativo = al revés)
volatile bool cmdScratchSalir = false;      // true: sale del scratch y reanuda exactamente donde quedó el plato
volatile bool cmdOnda = false;              // true: Core 0 calcula la waveform de la pista actual

// Waveform (pico por columna) calculada por Core 0 y leída por Core 1. No usa FFT: es solo amplitud.
constexpr int ONDA_N = 148;
volatile uint8_t ondaPico[ONDA_N];
volatile int ondaTrack = -1;                // pista a la que pertenece ondaPico[]

// Waveform con zoom: ventana [zoomIni, zoomIni+zoomSpan) de la pista, calculada bajo demanda por Core 0
volatile uint8_t ondaZoomPico[ONDA_N];
volatile int32_t zoomIni = 0, zoomSpan = 0;
volatile int zoomTrack = -1;
volatile int32_t zoomSeq = 0;               // sube cada vez que Core 0 termina una ventana
volatile int32_t cmdZoomCentro = -1;        // >= 0: pide ventana centrada en ese frame
volatile int32_t cmdZoomSpan = 0;

// =====================================================
//  Reproductor WAV con reversa y seek rápido (PCM 16 bits)
// =====================================================
class MiuProcessin : public AudioGenerator {
public:

  bool begin(AudioFileSource *source, AudioOutput *output) override {
    fuente = source; salida = output;
    activo = false; iniciado = false; pausado = false;
    if (!leerCabecera()) return false;
    salida->SetRate(rateActual());
    salida->SetChannels(canales);
    if (!salida->begin()) return false;
    iniciado = true;
    pos = 0; fpos = 0; fileFrame = -1;
    rHead = 0; rCount = 0;
    hLo = 0; hHi = 0;
    reversa = false; bloque = false; bloqueFalla = false;
    loopOn = false;
    scratchOn = false; scrHavePend = false; sPend = false;
    granOn = false; gHavePend = false; scrLo = scrHi = 0;
    activo = true;
    for (int i = 0; i < 12; i++) leerSlice();
    return true;
  }

  bool loop() override {
    #if DEBUG_REV
        uint32_t t0 = micros();
        bool r = bucle();
        uint32_t d = micros() - t0;
        if (d > maxLoopUs) maxLoopUs = d;
        return r;
    #else
        return bucle();
    #endif
  }

  bool stop() override {
    if (iniciado) { salida->stop(); iniciado = false; }
    activo = false;
    pausado = false;
    return true;
  }

  bool isRunning() override { return activo; }
  void setPausa(bool p) { pausado = p; }
  bool estaPausado() const { return pausado; }

  // Salta a una fracción 0.0 .. 1.0 de la canción (scrubbing)
  void seekFraccion(float frac) {
    if (!activo || totalFrames <= 0) return;
    frac = constrain(frac, 0.0f, 0.999f);
    seekFrame((int32_t)(frac * totalFrames));
  }

  // Salta a un frame exacto (cue points y scrubbing)
  void seekFrame(int32_t target) {
    if (!activo || totalFrames <= 0) return;
    target = constrain(target, (int32_t)0, totalFrames - 1);
    scratchOn = false; scrHavePend = false;
    granOn = false;
    if (loopOn) {
      // El loop sigue activo: se re-ancla en el nuevo punto con la misma longitud
      int32_t len = loopEnd - loopStart;
      loopStart = target;
      loopEnd = target + len;
      if (loopEnd > totalFrames) loopEnd = totalFrames;
      if (loopEnd - loopStart < 16) loopOn = false;
    }
    recalcWin();

    if (iniciado && salida) {
      salida->flush();
    }

    pos = target;
    rHead = 0;
    rCount = 0;
    hLo = target;
    hHi = target;

    if (reversa) {
      fpos = target - 1;
      prepararReversa();
    } else {
      fpos = target;
      bloque = false;
      bloqueFalla = false;
      fileFrame = -1;
    }

    for (int i = 0; i < 8; i++) {
      if (!leerSlice()) break;
    }
  }

  // ================= SCRATCH ESTILO VINILO =================
  // Core 1 solo manda la velocidad objetivo del plato (cmdScratchVelQ). Aquí se lee el archivo a
  // velocidad variable (con interpolación lineal) y se manda a I2S a la tasa fija: al frenar, acelerar
  // o invertir el giro el pitch sube y baja como un disco de verdad un poco granulado si  lo ahces muy rapido
  // La caché es una ventana deslizante: solo se leen de la SD trozos pequeños (256 frames) por delante
  // del plato, igual que en reproducción normal, así no hay lecturas largas que dejen sin audio a I2S.
  void scratchIniciar(int32_t frame) {
    if (!activo || totalFrames <= 2) return;
    frame = constrain(frame, (int32_t)0, totalFrames - 2);
    scratchOn = true;
    scrHavePend = false;
    scrI = frame; scrF = 0;
    scrVq = reversa ? -65536 : 65536;      // arranca a la velocidad con la que sonaba
    granOn = false;
    scrLo = scrHi = 0;
    scrMiss(frame, !reversa);          // ventana inicial alrededor del plato
    scratchRellenar(6);
    pos = frame;
  }

  // Sale del scratch y la reproducción normal sigue desde el frame exacto donde quedó el plato
  void scratchSalir() {
    if (!scratchOn) return;
    scratchOn = false; scrHavePend = false;
    resync(constrain(scrI, (int32_t)0, totalFrames - 1));
  }
  
  bool scratchActivo() const { return scratchOn; }

  // Waveform: muestrea ONDA_N puntos repartidos por toda la pista (128 frames cada uno) y guarda el pico.
  // Tarda ~0.2-0.4 s y corta el audio una vez; se llama solo cuando se pide (entrar a scrub con vista WAVE).
  void calcularOnda(int trackIdx) {
    if (!activo || scratchOn || totalFrames <= 0 || !fuente) return;
    const int32_t keep = pos;
    const uint32_t b = bpf();
    int16_t buf[128 * 2];
    for (int c = 0; c < ONDA_N; c++) {
      int32_t f = (int32_t)(((int64_t)(2 * c + 1) * totalFrames) / (2 * ONDA_N)) - 64;
      if (f > totalFrames - 128) f = totalFrames - 128;
      if (f < 0) f = 0;
      int32_t n = totalFrames - f; if (n > 128) n = 128;
      int32_t mx = 0;
      if (n > 0 && fuente->seek(dataStart + (uint32_t)f * b, SEEK_SET)) {
        int got = fuente->read((uint8_t *)buf, (uint32_t)n * b) / (int)b;
        for (int i = 0; i < got * (int)canales; i++) {
          int32_t v = buf[i]; if (v < 0) v = -v;
          if (v > mx) mx = v;
        }
      }
      int32_t p = mx >> 7; if (p > 255) p = 255;
      ondaPico[c] = (uint8_t)p;
    }
    ondaTrack = trackIdx;
    resync(keep);
  }

  // Waveform con zoom. Ventanas de hasta 16384 frames se leen completas (exacto); las más grandes se
  // muestrean por columnas. Si hay scratch en curso solo se invalida la caché; si no, se re-ancla.
  void calcularZoom(int32_t centro, int32_t span, int trackIdx) {
    if (!activo || totalFrames <= 0 || !fuente) return;
    const bool sc = scratchOn;
    const int32_t keep = pos;
    if (span > totalFrames) span = totalFrames;
    if (span < 1) span = 1;
    int32_t ini = centro - span / 2;
    if (ini > totalFrames - span) ini = totalFrames - span;
    if (ini < 0) ini = 0;
    const uint32_t b = bpf();
    uint8_t pk[ONDA_N];
    memset(pk, 0, sizeof pk);

    if (span <= 16384) {
      int32_t f = ini; const int32_t fin = ini + span;
      fuente->seek(dataStart + (uint32_t)ini * b, SEEK_SET);
      while (f < fin) {
        int32_t n = fin - f; if (n > SCR_N) n = SCR_N;
        int got = fuente->read((uint8_t *)scrBuf, (uint32_t)n * b) / (int)b;
        if (got <= 0) break;
        for (int i = 0; i < got; i++) {
          int32_t c = ((f - ini + i) * ONDA_N) / span;
          if (c >= ONDA_N) c = ONDA_N - 1;
          const int16_t *q = &scrBuf[i * canales];
          int32_t v = q[0]; if (v < 0) v = -v;
          if (canales == 2) { int32_t w = q[1]; if (w < 0) w = -w; if (w > v) v = w; }
          int32_t p = v >> 7; if (p > 255) p = 255;
          if (p > pk[c]) pk[c] = (uint8_t)p;
        }
        f += got;
      }
    } else {
      int16_t buf[128 * 2];
      for (int c = 0; c < ONDA_N; c++) {
        int32_t f = ini + (int32_t)(((int64_t)(2 * c + 1) * span) / (2 * ONDA_N)) - 64;
        if (f > totalFrames - 128) f = totalFrames - 128;
        if (f < 0) f = 0;
        int32_t n = totalFrames - f; if (n > 128) n = 128;
        int32_t mx = 0;
        if (n > 0 && fuente->seek(dataStart + (uint32_t)f * b, SEEK_SET)) {
          int got = fuente->read((uint8_t *)buf, (uint32_t)n * b) / (int)b;
          for (int i = 0; i < got * (int)canales; i++) { int32_t v = buf[i]; if (v < 0) v = -v; if (v > mx) mx = v; }
        }
        int32_t p = mx >> 7; if (p > 255) p = 255;
        pk[c] = (uint8_t)p;
      }
    }
    for (int c = 0; c < ONDA_N; c++) ondaZoomPico[c] = pk[c];
    zoomIni = ini; zoomSpan = span; zoomTrack = trackIdx;
    zoomSeq = zoomSeq + 1;
    scrLo = scrHi = 0;                       // scrBuf se usó como temporal: la caché ya no vale
    if (sc || granOn) { fileFrame = -1; } else { resync(keep); }
  }

  void setReversa(bool r) {
    if (!activo || r == reversa) return;
    if (pos < 0) pos = 0;
    if (pos > totalFrames) pos = totalFrames;
    reversa = r;
    granOn = false;
    rHead = 0; rCount = 0;
    if (r) {
      fpos = pos - 1;
      prepararReversa();
    } else {
      fpos = pos;
      bloque = false; fileFrame = -1;
    }
    for (int i = 0; i < 12; i++) { if (!leerSlice()) break; }
  }
  bool enReversa() const { return reversa && activo; }

  // ---- Mini-loop (solo hacia adelante; en reversa se ignora) ----
  bool loopActivo() const { return loopOn && activo; }
  int32_t loopIni() const { return loopStart; }
  int32_t loopFin() const { return loopEnd; }

  // Activa el loop desde la posición actual con 'len' frames.
  // Si ya estaba activo, cambia la longitud y lo re-dispara desde el inicio del loop.
  void loopSet(int32_t len) {
    if (!activo || totalFrames <= 0) return;
    if (len < 64) len = 64;
    if (!loopOn) {
      int32_t s = constrain(pos, (int32_t)0, totalFrames - 1);
      int32_t e = s + len;
      if (e > totalFrames) e = totalFrames;
      if (e - s < 16) return;
      loopStart = s; loopEnd = e; loopOn = true;
      if (!reversa) {
        // Lo ya leído por adelantado más allá del fin del loop se descarta
        int32_t keep = e - pos;
        if ((int32_t)rCount > keep) { rCount = (uint32_t)keep; fpos = e; }
      }
    } else {
      int32_t e = loopStart + len;
      if (e > totalFrames) e = totalFrames;
      loopEnd = e;
      granOn = false;                       // re-dispara también el scan granular
      if (!reversa) { rCount = 0; pos = loopStart; fpos = loopStart; }
    }
    recalcWin();
  }

  // Desactiva el loop y la canción sigue desde donde estaba dentro del loop
  void loopOff() {
    if (!loopOn) return;
    loopOn = false;
    granOn = false; fileFrame = -1;
    if (!reversa && activo) { rCount = 0; fpos = pos; }
  }

  void setVel(float v) {
    vel = v;
    if (iniciado) salida->SetRate(rateActual());
  }
  uint32_t rateActual() const { return (uint32_t)(rate * vel + 0.5f); }

  uint32_t vacios = 0;
#if DEBUG_REV
  uint32_t maxLoopUs = 0, maxSeekUs = 0;
  void resetStats() { maxLoopUs = 0; maxSeekUs = 0; }
#endif

  float progreso() const { //barra de progreso
    if (totalFrames <= 0) return 0;
    return (float)constrain(pos, (int32_t)0, totalFrames) / totalFrames;
  }
  uint32_t seg() const { return constrain(pos, (int32_t)0, totalFrames) / rate; }
  uint32_t segTotal() const { return totalFrames / rate; }
  int32_t posicionFrame() const { return constrain(pos, (int32_t)0, totalFrames); }
  int32_t framesTotales() const { return totalFrames; }
  uint32_t sampleRateBase() const { return rate; }
  uint32_t dataOffset() const { return dataStart; }
  uint16_t numCanales() const { return canales; }
  uint32_t colchon() const { return rCount; }   // frames listos en el ring

  // ---- Efectos de salida: bitcrusher + ventana del mini-loop ----
  void setBits(int b) { crushBits = constrain(b, 1, 16); }
  void setHold(int h) { crushHold = constrain(h, 1, 38); holdCnt = 0; } // este es el sample and hold del wav tipico sonido redux en ableton por ejempla
  void setWin(int tipo, int amtPct) {
    winTipo = constrain(tipo, 0, 3);
    winAmt = constrain(amtPct, 5, 100);
    construirVentana();
    recalcWin();
  }
  // Scan granular: idx -5..-1 = el grano retrocede, 0 = OFF, 1..5 = avanza (1/SCAN_DEN[|idx|-1] del grano por vuelta)
  void setScan(int idx, int voces) {
    scanIdx = constrain(idx, -SCAN_N, SCAN_N);
    voces = constrain(voces, 1, 2);
    if (voces != scanVoces) { scanVoces = voces; granOn = false; }
  }
  bool granActivo() const { return granOn; }

private:
  static constexpr int RING = 8192;
  static constexpr int HIST = 16384;
  static constexpr int SLICE = 256;
  static constexpr int MAX_SLICES = 10;
  static constexpr int REV_SECT = 32;
  static constexpr uint32_t SEEK_STEP = 512UL * 1024;   // el seek hacia atrás se hace en pasos de 512 KB (1-2 sectores de FAT cada uno)
  static constexpr int PREFETCH_MIN = 2048;
  AudioFileSource *fuente = nullptr;
  AudioOutput *salida = nullptr;
  bool activo = false, iniciado = false, reversa = false, pausado = false;
  float vel = 1.0f;
  uint32_t rate = 48000, dataStart = 0, dataLen = 0;
  uint16_t canales = 2;
  int32_t totalFrames = 0;
  int32_t pos = 0;
  int32_t fpos = 0;
  int32_t fileFrame = -1;
  uint32_t rHead = 0, rCount = 0;
  int16_t ring[RING * 2];
  int16_t tmp[SLICE * 2];
  int16_t stage[REV_SECT * 256];
  int16_t hist[HIST * 2];
  int32_t hLo = 0, hHi = 0;
  bool bloque = false, bloqueFalla = false;
  uint8_t revSect = 4;
  int32_t bFrom = 0, bN = 0;
  bool sPend = false;                 // seek hacia atrás en curso (por pasos)
  uint32_t sTarget = 0, sCur = 0;
  uint32_t bGot = 0;
  bool loopOn = false;
  int32_t loopStart = 0, loopEnd = 0;

  // scratch: posición Q16.16 (scrI + scrF/65536), velocidad Q16 y caché de audio alrededor del plato
  static constexpr int SCR_N = 8192;            // frames en la ventana deslizante (potencia de 2). 8192 = granos más largos+16 KB, 4092 grano shico
  static constexpr int SCR_CHUNK = 256;         // frames por lectura de SD (1 KB: igual que SLICE en reproducción normal)
  static constexpr int SCR_AHEAD = SCR_N * 3 / 4;   // colchón que se intenta tener por delante del plato
  static constexpr int SCR_BATCH = 256;         // muestras máx. por llamada a loop()
  static constexpr int SCR_SLEW_SHIFT = 10;     // suavizado de la velocidad: 10 = ~20 ms. Más alto = más pesado
  static constexpr int32_t SCR_SNAP = 512;
  bool scratchOn = false, scrHavePend = false;
  int16_t scrPend[2] = {0, 0};
  int32_t scrI = 0, scrVq = 0;
  uint32_t scrF = 0;
  int16_t scrBuf[SCR_N * 2];                    // anillo estéreo indexado por (frame & (SCR_N-1)); válido en [scrLo, scrHi)
  int32_t scrLo = 0, scrHi = 0;

  // scan granular (comparte la ventana scrBuf con el scratch; son excluyentes)
  static constexpr int32_t GR_MAX = ((int32_t)SCR_N - SCR_CHUNK) * 4 / 7;   // grano máximo (frames) que cabe en la ventana
  struct GVoz { int32_t ph, src, espera; bool on; };
  GVoz gv[2] = {{0, 0, 0, false}, {0, 0, 0, false}};
  bool granOn = false, gHavePend = false;
  int16_t gPend[2] = {0, 0};
  int32_t scanPos = 0, scanOrigen = 0;
  int gUlt = 0;
  int scanIdx = 0, scanVoces = 1;

  // bitcrusher (16 bits / hold 1 = sin efecto)
  uint8_t crushBits = 16, crushHold = 1, holdCnt = 0;
  int32_t holdL = 0, holdR = 0;
  // ventana del loop: winTab = mitad ascendente (0..1 en Q15), winEdge = frames de cada borde
  int winTipo = 0, winAmt = 100;
  int32_t winEdge = 0;
  uint16_t winTab[257];

  void construirVentana() { //windowing para el loop (suavizador de loop pues)
    for (int i = 0; i <= 256; i++) {
      const float u = i / 256.0f;
      float v;
      switch (winTipo) {
        case 1:  v = 0.5f * (1.0f - cosf(PI * u)); break;                       // Hann
        case 2:  v = 1.0f - (1.0f - u) * (1.0f - u); break;                     // Welch
        case 3:  v = 0.35875f - 0.48829f * cosf(PI * u)                         // Blackman-Harris
                   + 0.14128f * cosf(2.0f * PI * u) - 0.01168f * cosf(3.0f * PI * u); break;
        default: v = 1.0f;
      }
      if (v < 0.0f) v = 0.0f;
      if (v > 1.0f) v = 1.0f;
      winTab[i] = (uint16_t)(v * 32768.0f + 0.5f);
    }
  }

  void recalcWin() {
    winEdge = 0;
    if (!loopOn || winTipo == 0) return;
    int32_t e = (int32_t)(((loopEnd - loopStart) / 2) * (int32_t)winAmt / 100);
    winEdge = (e < 1) ? 1 : e;
  }

  bool hayFx() const { return crushBits < 16 || crushHold > 1 || (winEdge > 0 && loopOn && !reversa); }

  void fxCalc(const int16_t *in, int16_t *o) {
    int32_t l = in[0], r = in[1];
    if (winEdge > 0 && loopOn && !reversa && !granOn) {
      const int32_t L = loopEnd - loopStart;
      const int32_t p = pos - loopStart;
      if (p >= 0 && p < L) {
        const int32_t q = L - 1 - p;
        const int32_t d = (p < winEdge) ? p : ((q < winEdge) ? q : -1);
        if (d >= 0) {
          const int32_t g = winTab[(d * 256) / winEdge];
          l = (l * g) >> 15;
          r = (r * g) >> 15;
        }
      }
    }
    if (crushHold > 1) {
      if (holdCnt == 0) { holdL = l; holdR = r; } else { l = holdL; r = holdR; }
    }
    if (crushBits < 16) {
      const int sh = 16 - crushBits;
      const int32_t half = 1 << (sh - 1);
      l = ((l + half) >> sh) << sh;
      r = ((r + half) >> sh) << sh;
      if (l > 32767) l = 32767;
      if (r > 32767) r = 32767;
    }
    o[0] = (int16_t)l;
    o[1] = (int16_t)r;
  }

  uint32_t bpf() const { return 2u * canales; }

  // Re-ancla la reproducción normal en 'target' sin tocar el loop ni vaciar I2S
  void resync(int32_t target) {
    pos = target;
    rHead = 0; rCount = 0;
    hLo = target; hHi = target;
    if (reversa) {
      fpos = target - 1;
      prepararReversa();
    } else {
      fpos = target;
      bloque = false; bloqueFalla = false;
      fileFrame = -1;
    }
    for (int i = 0; i < 8; i++) { if (!leerSlice()) break; }
  }

  // Lee n (<= SCR_CHUNK) frames desde 'start' y los mete en el anillo. Actualiza la ventana [scrLo, scrHi).
  bool scrLeer(int32_t start, int32_t n) {
    const uint32_t b = bpf();
    if (start < 0 || start >= totalFrames) return false;
    if (n > totalFrames - start) n = totalFrames - start;
    if (n > SCR_CHUNK) n = SCR_CHUNK;
    if (n <= 0) return false;
    if (fileFrame != start) irA(dataStart + (uint32_t)start * b);
    const int got = fuente->read((uint8_t *)tmp, (uint32_t)n * b) / (int)b;
    if (got <= 0) { fileFrame = -1; return false; }
    fileFrame = start + got;
    for (int i = 0; i < got; i++) {
      const int ix = (((start + i) & (SCR_N - 1)) << 1);
      if (canales == 1) { scrBuf[ix] = tmp[i]; scrBuf[ix + 1] = tmp[i]; }
      else              { scrBuf[ix] = tmp[2 * i]; scrBuf[ix + 1] = tmp[2 * i + 1]; }
    }
    if (start == scrHi)             { scrHi = start + got; if (scrHi - scrLo > SCR_N) scrLo = scrHi - SCR_N; }
    else if (start + got == scrLo)  { scrLo = start;       if (scrHi - scrLo > SCR_N) scrHi = scrLo + SCR_N; }
    else                            { scrLo = start; scrHi = start + got; }
    return true;
  }

  // El frame pedido no está en la ventana (salto grande): se reancla leyendo un trozo alrededor de él
  void scrMiss(int32_t f, bool fwd) {
    int32_t st = f - (fwd ? 32 : SCR_CHUNK - 32);
    if (st > totalFrames - 1) st = totalFrames - 1;
    if (st < 0) st = 0;
    scrLo = scrHi = st;
    scrLeer(st, SCR_CHUNK);
  }

  void scratchMuestra(int32_t f, bool fwd, int32_t &l, int32_t &r) {
    if (f < 0) f = 0;
    if (f > totalFrames - 1) f = totalFrames - 1;
    if (f < scrLo || f >= scrHi) {
      scrMiss(f, fwd);
      if (f < scrLo || f >= scrHi) { l = 0; r = 0; return; }
    }
    const int ix = ((f & (SCR_N - 1)) << 1);
    l = scrBuf[ix]; r = scrBuf[ix + 1];
  }

  // Mantiene SCR_AHEAD frames por delante del plato leyendo trozos de 256 (máx. maxC por llamada)
  void scratchRellenar(int maxC) {
    if (scrI < scrLo || scrI >= scrHi) return;          // la ventana no cubre al plato: lo resuelve scrMiss
    const bool fwd = (scrVq >= 0);
    for (int c = 0; c < maxC; c++) {
      if (fwd) {
        if (scrHi >= totalFrames || scrHi - scrI >= SCR_AHEAD) break;
        if (!scrLeer(scrHi, SCR_CHUNK)) break;
      } else {
        if (scrLo <= 0 || scrI - scrLo >= SCR_AHEAD) break;
        const int32_t n = (scrLo < SCR_CHUNK) ? scrLo : SCR_CHUNK;
        if (!scrLeer(scrLo - n, n)) break;
      }
    }
  }

  void scratchGen(int16_t *o) {
    // inercia: la velocidad real persigue a la objetivo
    const int32_t tgt = cmdScratchVelQ;
    const int32_t d = tgt - scrVq;
    if (d > -SCR_SNAP && d < SCR_SNAP) scrVq = tgt; else scrVq += d >> SCR_SLEW_SHIFT;

    // avanzar la aguja
    const int32_t nf = (int32_t)scrF + scrVq;
    scrI += nf >> 16;
    scrF = (uint32_t)(nf & 0xFFFF);
    if (scrI < 0) { scrI = 0; scrF = 0; scrVq = 0; }
    else if (scrI > totalFrames - 2) { scrI = totalFrames - 2; scrF = 0; scrVq = 0; }

    // interpolación lineal entre dos frames
    const bool fwd = (scrVq >= 0);
    int32_t l0, r0, l1, r1;
    scratchMuestra(scrI, fwd, l0, r0);
    scratchMuestra(scrI + 1, fwd, l1, r1);
    const int32_t fr = (int32_t)(scrF >> 1);                    // 0..32767
    int32_t l = l0 + (((l1 - l0) * fr) >> 15);
    int32_t r = r0 + (((r1 - r0) * fr) >> 15);

    // la amplitud cae con la velocidad (plato casi parado = silencio, sin DC ni clics)
    int32_t g = (scrVq < 0) ? -scrVq : scrVq;                   // 0.5x o más = ganancia completa
    if (g > 32768) g = 32768;
    o[0] = (int16_t)((l * g) >> 15);
    o[1] = (int16_t)((r * g) >> 15);
  }

  bool scratchBucle() {
    bool lleno = false;
    for (int n = 0; n < SCR_BATCH; n++) {
      if (!scrHavePend) { scratchGen(scrPend); scrHavePend = true; }
      if (!salida->ConsumeSample(scrPend)) { lleno = true; break; }   // I2S lleno: se reintenta la misma muestra
      scrHavePend = false;
    }
    // Relleno incremental: un trozo de 1 KB cuando I2S acaba de llenarse (o si el colchón se está acabando)
    const bool fwd = (scrVq >= 0);
    const int32_t ahead = fwd ? (scrHi - scrI) : (scrI - scrLo);
    if (lleno || ahead < 512) scratchRellenar(ahead < SCR_AHEAD / 2 ? 2 : 1);
    pos = constrain(scrI, (int32_t)0, totalFrames);
    return true;
  }

  // ================= SCAN GRANULAR DEL LOOP =================
  // El mini-loop es un "grano" de L frames con su ventana (Hann, etc.). En cada arranque de grano el punto de
  // inicio avanza (o retrocede) 'hop' frames, como el SCAN de un sinte granular. Con 2 voces hay dos granos del
  // mismo archivo en posiciones distintas, desfasados medio grano y sumados (con Hann = suma constante).
  // Todo sale de la ventana deslizante de la caché, así que a la SD solo se le piden frames nuevos en trozos de 1 KB.
  bool granWanted() const {
    const int32_t L = loopEnd - loopStart;
    return scanIdx != 0 && loopOn && !reversa && L >= 64 && L <= GR_MAX;
  }

  int32_t granHop(int32_t L) const {
    const int k = (scanIdx < 0 ? -scanIdx : scanIdx) - 1;
    int32_t h = L / SCAN_DEN[k] / scanVoces;
    // Tope según lo que cabe en la ventana: con granos largos el scan rápido se limita solo (con SCR_N mayor llega más lejos)
    const int32_t hm = ((int32_t)SCR_N - SCR_CHUNK - L) / 4;
    if (h > hm) h = hm;
    if (h < 1) h = 1;
    return (scanIdx < 0) ? -h : h;
  }

  // Asegura en la ventana: el inicio del próximo grano, su contenido (L frames) y margen en el sentido del scan
  void granRellenar(int maxC) {
    const int32_t L = loopEnd - loopStart;
    const int32_t hop = granHop(L);
    const int32_t ah = 2 * (hop < 0 ? -hop : hop) + SCR_CHUNK;
    int32_t needLo = scanPos - (hop < 0 ? ah : 0); if (needLo < 0) needLo = 0;
    int32_t needHi = scanPos + L + (hop > 0 ? ah : 0); if (needHi > totalFrames) needHi = totalFrames;
    for (int c = 0; c < maxC; c++) {
      if (scrHi <= scrLo || scanPos < scrLo || scanPos >= scrHi) {
        scrLo = scrHi = scanPos;
        if (!scrLeer(scanPos, SCR_CHUNK)) break;
      } else if (scrHi < needHi) {
        const int32_t n = (needHi - scrHi < SCR_CHUNK) ? (needHi - scrHi) : SCR_CHUNK;
        if (!scrLeer(scrHi, n)) break;
      } else if (scrLo > needLo) {
        const int32_t d = scrLo - needLo;
        const int32_t n = (d < SCR_CHUNK) ? d : SCR_CHUNK;
        if (!scrLeer(scrLo - n, n)) break;
      } else {
        break;
      }
    }
  }

  void granIniciar() {
    const int32_t L = loopEnd - loopStart;
    granOn = true; gHavePend = false;
    scanOrigen = loopStart; scanPos = loopStart;
    gv[0].ph = L; gv[0].src = loopStart; gv[0].espera = 0;     gv[0].on = true;    // arranca en la primera muestra
    gv[1].ph = 0; gv[1].src = loopStart; gv[1].espera = L / 2; gv[1].on = false;   // la 2ª voz entra medio grano después
    gUlt = 0;
    scrLo = scrHi = 0;
    granRellenar(24);
  }

  void granSalir() {
    granOn = false; gHavePend = false;
    resync(loopStart);
  }

  // Arranca un grano en la voz idx en 'scanPos' y mueve scanPos al siguiente punto. La caja del loop en la barra
  // sigue al grano. Al llegar al borde del archivo el scan vuelve al punto donde se disparó el loop.
  void granArranca(int idx, int32_t L) {
    GVoz &g = gv[idx];
    g.src = scanPos; g.ph = 0; gUlt = idx;
    loopStart = scanPos; loopEnd = scanPos + L;
    int32_t nx = scanPos + granHop(L);
    if (nx < 0 || nx + L > totalFrames) nx = scanOrigen;
    scanPos = nx;
  }

  void granGen(int16_t *o) {
    const int32_t L = loopEnd - loopStart;
    const bool fwd = (granHop(L) >= 0);
    int32_t aL = 0, aR = 0;
    for (int v = 0; v < scanVoces; v++) {
      GVoz &g = gv[v];
      if (!g.on) { if (g.espera-- > 0) continue; g.on = true; g.ph = L; }
      if (g.ph >= L) granArranca(v, L);
      int32_t l, r;
      scratchMuestra(g.src + g.ph, fwd, l, r);
      if (winEdge > 0) {                       // misma ventana que el loop normal (tipo y ancho del menú)
        const int32_t q = L - 1 - g.ph;
        const int32_t d = (g.ph < winEdge) ? g.ph : ((q < winEdge) ? q : -1);
        if (d >= 0) {
          const int32_t w = winTab[(d * 256) / winEdge];
          l = (l * w) >> 15; r = (r * w) >> 15;
        }
      }
      aL += l; aR += r;
      g.ph++;
    }
    if (scanVoces == 2 && winEdge == 0) { aL >>= 1; aR >>= 1; }     // sin ventana: evita que 2 voces clipeen
    if (aL > 32767) aL = 32767; else if (aL < -32768) aL = -32768;
    if (aR > 32767) aR = 32767; else if (aR < -32768) aR = -32768;
    int16_t in[2] = {(int16_t)aL, (int16_t)aR};
    if (crushBits < 16 || crushHold > 1) fxCalc(in, o);
    else { o[0] = in[0]; o[1] = in[1]; }
  }

  bool granBucle() {
    bool lleno = false;
    for (int n = 0; n < SCR_BATCH; n++) {
      if (!gHavePend) { granGen(gPend); gHavePend = true; }
      if (!salida->ConsumeSample(gPend)) { lleno = true; break; }
      gHavePend = false;
      if (crushHold > 1 && ++holdCnt >= crushHold) holdCnt = 0;
    }
    granRellenar(lleno ? 2 : 3);
    const GVoz &u = gv[gUlt];
    pos = constrain(u.src + u.ph, (int32_t)0, totalFrames);
    return true;
  }
  bool hayMas() const { return reversa ? (fpos >= 0 || bloque) : (loopOn || fpos < totalFrames); }

  bool bucle() {
    if (!activo) return false;
    if (pausado) return true;
    if (scratchOn) return scratchBucle();
    if (granWanted()) {
      if (!granOn) granIniciar();
      return granBucle();
    } else if (granOn) {
      granSalir();
    }

    for (int k = 0; k <= MAX_SLICES; k++) {
      bool i2sLleno = false;
      while (rCount > 0) {
        int16_t *fr = &ring[rHead * 2];
        int16_t *sal = fr;
        int16_t fx[2];
        if (hayFx()) { fxCalc(fr, fx); sal = fx; }
        if (!salida->ConsumeSample(sal)) { i2sLleno = true; break; }
        if (crushHold > 1 && ++holdCnt >= crushHold) holdCnt = 0;
        if (!reversa) histPush(pos, fr);
        rHead = (rHead + 1) & (RING - 1);
        rCount--;
        pos += reversa ? -1 : 1;
        if (loopOn && !reversa && pos >= loopEnd) pos = loopStart;
      }
      if (!i2sLleno && rCount == 0 && hayMas()) vacios++;
      if (rCount == 0 && !hayMas()) {
        if (!reversa) { activo = false; return false; }
        reversa = false; pos = 0; fpos = 0; rHead = 0;
        fileFrame = -1; bloque = false; bloqueFalla = false; sPend = false;
      }
      if ((uint32_t)RING - rCount >= (uint32_t)SLICE && hayMas()) {
        if (!leerSlice()) break;
      } else {
        break;
      }
    }
    return true;
  }

  void histPush(int32_t f, const int16_t *p) {
    if (f < hLo || f > hHi) { hLo = f; hHi = f; }
    int32_t i = (f & (HIST - 1)) * 2;
    hist[i] = p[0];
    hist[i + 1] = p[1];
    if (f == hHi) {
      hHi++;
      if (hHi - hLo > HIST) hLo = hHi - HIST;
    }
  }

  void meter(const int16_t *p) {
    uint32_t i = ((rHead + rCount) & (RING - 1)) * 2;
    ring[i] = p[0];
    ring[i + 1] = (canales == 2) ? p[1] : p[0];
    rCount++;
  }

  void meterHist(int32_t f) {
    const int16_t *p = &hist[(f & (HIST - 1)) * 2];
    uint32_t i = ((rHead + rCount) & (RING - 1)) * 2;
    ring[i] = p[0];
    ring[i + 1] = p[1];
    rCount++;
  }

  void irA(uint32_t byte) {
#if DEBUG_REV
    uint32_t t0 = micros();
    fuente->seek(byte, SEEK_SET);
    uint32_t d = micros() - t0;
    if (d > maxSeekUs) maxSeekUs = d;
#else
    fuente->seek(byte, SEEK_SET);
#endif
  }

  bool leerSlice() { return reversa ? leerReversa() : leerAdelante(); }

  bool leerAdelante() {
    const uint32_t b = bpf();
    int32_t limite = totalFrames;
    if (loopOn && !reversa) {
      if (fpos >= loopEnd) fpos = loopStart;
      limite = loopEnd;
    }
    if (fpos >= totalFrames) return false;

    if (fpos >= hLo && fpos < hHi) {
      int32_t n = hHi - fpos; if (n > limite - fpos) n = limite - fpos; if (n > SLICE) n = SLICE;
      for (int32_t i = 0; i < n; i++) meterHist(fpos + i);
      fpos += n;
      return true;
    }

    int32_t desde = fpos;
    int32_t n = limite - fpos; if (n > SLICE) n = SLICE;
    if (fileFrame != desde) irA(dataStart + (uint32_t)desde * b);
    int32_t got = fuente->read(tmp, (uint32_t)n * b) / b;
    fileFrame = desde + got;
    if (got < n) { totalFrames = desde + got; n = got; }
    if (n <= 0) return false;
    for (int32_t i = 0; i < n; i++) meter(tmp + i * canales);
    fpos = desde + n;
    return true;
  }

  uint8_t primerBloqueSect(int32_t framesEnRam) const {
    const int32_t fps = 512 / (2 * canales);
    int32_t s = framesEnRam / fps / 3;
    int32_t maxS = (RING / 2) / fps;
    if (maxS > REV_SECT) maxS = REV_SECT;
    int32_t r = 4;
    while (r * 2 <= s && r * 2 <= maxS) r *= 2;
    return (uint8_t)r;
  }

  void crecerBloque() {
    const int32_t fps = 512 / (2 * canales);
    int32_t maxS = (RING / 2) / fps;
    if (maxS > REV_SECT) maxS = REV_SECT;
    int32_t s = (int32_t)revSect * 2;
    revSect = (uint8_t)(s > maxS ? maxS : s);
  }

  void prepararReversa() {
    bloque = false; bloqueFalla = false; fileFrame = -1; sPend = false;
    int32_t enRam = (fpos >= hLo && fpos < hHi) ? (fpos - hLo + 1) : 0;
    revSect = primerBloqueSect(enRam);
  }

  void iniciarBloque(int32_t top) {
    const uint32_t b = bpf();
    uint32_t finByte = dataStart + (uint32_t)(top + 1) * b;
    uint32_t sect = (finByte - 1) / 512;
    uint32_t iniByte = (sect >= (uint32_t)(revSect - 1)) ? (sect - (revSect - 1)) * 512 : 0;
    int32_t fd = (iniByte <= dataStart) ? 0 : (int32_t)((iniByte - dataStart + b - 1) / b);
    if (fd > top) fd = top;
    bFrom = fd; bN = top - fd + 1; bGot = 0; bloque = true;
    // Un seek hacia atrás en FAT recorre la cadena de clusters DESDE EL INICIO del archivo (SdFat: "must follow chain
    // from first cluster"), así que cuesta más conforme avanza la canción. En vez de un seek largo que deja sin audio a
    // I2S, se hace en pasos hacia adelante (baratos) repartidos entre las vueltas de loop().
    sTarget = dataStart + (uint32_t)fd * b;
    if (sTarget <= SEEK_STEP) { irA(sTarget); sPend = false; }
    else { sCur = 0; sPend = true; }
  }

  void avanzarSeek() {
    uint32_t nx = sCur + SEEK_STEP;
    if (nx >= sTarget) { nx = sTarget; sPend = false; }
    irA(nx);
    sCur = nx;
  }

  bool bloqueListo() const { return bloque && bGot >= (uint32_t)bN * bpf(); }

  bool avanzarBloque() {
    if (sPend) { avanzarSeek(); return true; }
    const uint32_t b = bpf();
    const uint32_t total = (uint32_t)bN * b;
    const uint32_t off = dataStart + (uint32_t)bFrom * b + bGot;
    uint32_t pedir = 512 - (off % 512);
    if (pedir > total - bGot) pedir = total - bGot;
    uint32_t leidos = fuente->read((uint8_t *)stage + bGot, pedir);
    bGot += leidos;
    if (leidos < pedir) { bloque = false; bloqueFalla = true; return false; }
    return true;
  }

  bool leerReversa() {
    if (fpos >= hLo && fpos < hHi) {
      if (rCount >= (uint32_t)PREFETCH_MIN && hLo > 0 && !bloqueFalla) {
        if (!bloque) iniciarBloque(hLo - 1);
        else if (!bloqueListo()) avanzarBloque();
      }
      int32_t n = fpos - hLo + 1; if (n > SLICE) n = SLICE;
      for (int32_t i = 0; i < n; i++) meterHist(fpos - i);
      fpos -= n;
      return true;
    }

    if (!bloque) {
      if (fpos < 0 || bloqueFalla) { fpos = -1; return false; }
      iniciarBloque(fpos);
    }
    if (!bloqueListo()) return avanzarBloque();

    if ((uint32_t)RING - rCount < (uint32_t)bN) return false;
    for (int32_t i = bN - 1; i >= 0; i--) meter(stage + i * canales);
    fpos = bFrom - 1;
    bloque = false;
    crecerBloque();
    return true;
  }

  bool leerCabecera() {
    uint8_t h[12];
    fuente->seek(0, SEEK_SET);
    if (fuente->read(h, 12) != 12) return false;
    if (memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) return false;
    uint32_t off = 12, tam = fuente->getSize();
    bool fmtOk = false;
    while (off + 8 <= tam) {
      uint8_t c[8];
      fuente->seek(off, SEEK_SET);
      if (fuente->read(c, 8) != 8) return false;
      uint32_t sz = c[4] | (c[5] << 8) | (c[6] << 16) | ((uint32_t)c[7] << 24);
      if (!memcmp(c, "fmt ", 4)) {
        uint8_t f[16];
        if (sz < 16 || fuente->read(f, 16) != 16) return false;
        uint16_t fmt = f[0] | (f[1] << 8);
        canales = f[2] | (f[3] << 8);
        rate = f[4] | (f[5] << 8) | (f[6] << 16) | ((uint32_t)f[7] << 24);
        uint16_t bits = f[14] | (f[15] << 8);
        if ((fmt != 1 && fmt != 0xFFFE) || bits != 16 || canales < 1 || canales > 2 || rate == 0) return false;
        fmtOk = true;
      } else if (!memcmp(c, "data", 4)) {
        if (!fmtOk) return false;
        dataStart = off + 8;
        dataLen = sz;
        if (dataLen == 0 || dataStart + dataLen > tam) dataLen = tam - dataStart;
        totalFrames = dataLen / (2 * canales);
        return totalFrames > 0;
      }
      off += 8 + sz + (sz & 1);
    }
    return false;
  }
};

// =====================================================
//  Módulo independiente: Encoder + Botones
// =====================================================
namespace Entrada {
  constexpr int PASOS_POR_CLIC = 2;
  constexpr unsigned long HOLD_MS = 280;
  constexpr unsigned long DOBLE_MS = 380;
  constexpr unsigned long REBOTE_MS = 15;

  volatile int32_t encPos = 0;
  int32_t encUltimo = 0;
  unsigned long tUltGiro = 0;
  int8_t TABLA_ENC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0}; //esta tabla es puti importante porque si el enc hace otra cosa lo ignora!

  struct Boton {
    int pin;
    bool crudo = false, abajo = false, consumido = false, evPress = false, evRelease = false;
    unsigned long tCrudo = 0, tPress = 0;
    explicit Boton(int p) : pin(p) {}
  };

  Boton bRev(REV), bSig(SIG), bSw(ENC_SW);
  bool revHold = false;
  bool chordActivo = false;
  unsigned long tUltimoClicRev = 0;
  unsigned long tUltimoClicSig = 0;
  unsigned long tUltimoClicEnc = 0; 

  struct Eventos {
    int32_t pasosGiro = 0;
    int32_t pasosRapidos = 0;
    bool swClic = false;
    bool swLongPress = false;
    bool swHoldFin = false;        // se SOLTÓ el encoder después de un hold (long press)
    bool swDobleClic = false;      // 2 clics del encoder seguidos (el 2º clic también emite swClic)
    bool sigClic = false;
    bool sigDobleClic = false;
    bool sigLongPress = false;
    bool revHoldInicio = false;
    bool revHoldFin = false;
    bool revDobleClic = false;
    bool revClic = false;
    bool revClicCancelar = false;
    bool chordSigRev = false;      // SIG y REV pulsados a la vez
  };

  void __not_in_flash_func(isr)() {
    static uint8_t estado = 0;
    uint32_t gpio = sio_hw->gpio_in;
    uint8_t a = (gpio >> ENC_A) & 1u;
    uint8_t b = (gpio >> ENC_B) & 1u;
    estado = ((estado << 2) | (a << 1) | b) & 0x0Fu;
    encPos += TABLA_ENC[estado];
  }

  void init() {
    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);
    pinMode(ENC_SW, INPUT_PULLUP);
    pinMode(REV, INPUT_PULLUP);
    pinMode(SIG, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_A), isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_B), isr, CHANGE);
  }

  static void leerBoton(Boton &b, unsigned long ahora) {
    bool lectura = (digitalRead(b.pin) == LOW);
    b.evPress = b.evRelease = false;
    if (lectura != b.crudo) { b.crudo = lectura; b.tCrudo = ahora; }
    if (b.crudo != b.abajo && ahora - b.tCrudo >= REBOTE_MS) {
      b.abajo = b.crudo;
      if (b.abajo) { b.tPress = ahora; b.consumido = false; b.evPress = true; }
      else b.evRelease = true;
    }
  }

  Eventos poll(bool revFijo) {
    Eventos ev;
    unsigned long ahora = millis();

    leerBoton(bRev, ahora);
    leerBoton(bSig, ahora);
    leerBoton(bSw, ahora);

    // SIG + REV a la vez: dispara el acorde UNA vez y anula los clics/holds de cada botón al soltarlos
    if (bRev.abajo && bSig.abajo) {
      if (!chordActivo) {
        chordActivo = true;
        ev.chordSigRev = true;
        bRev.consumido = bSig.consumido = true;
        tUltimoClicRev = tUltimoClicSig = 0;
        if (revHold) { revHold = false; ev.revHoldFin = true; }   // si REV ya estaba en hold, corta la reversa
      }
    } else if (!bRev.abajo && !bSig.abajo) {
      chordActivo = false;
    }

    if (bSig.abajo && !bSig.consumido && ahora - bSig.tPress > HOLD_MS) {
      bSig.consumido = true;
      ev.sigLongPress = true;
      tUltimoClicSig = 0;
    }
    if (bSig.evRelease && !bSig.consumido) {
      if (tUltimoClicSig && ahora - tUltimoClicSig < DOBLE_MS) {
        ev.sigDobleClic = true;
        tUltimoClicSig = 0;
      } else {
        ev.sigClic = true;
        tUltimoClicSig = ahora;
      }
    }

    if (bRev.abajo && !bRev.consumido && !revHold && !revFijo && ahora - bRev.tPress > HOLD_MS) {
      revHold = true;
      ev.revHoldInicio = true;
    }
    if (bRev.evRelease) {
      if (revHold) {
        ev.revHoldFin = true;
        revHold = false;
        tUltimoClicRev = 0;
      } else if (!bRev.consumido) {
        ev.revClic = true;
        if (revFijo) {
          ev.revClicCancelar = true;
          tUltimoClicRev = 0;
        } else if (tUltimoClicRev && ahora - tUltimoClicRev < DOBLE_MS) {
          ev.revDobleClic = true;
          tUltimoClicRev = 0;
        } else {
          tUltimoClicRev = ahora;
        }
      }
    }

    int32_t pos = encPos;
#if DEBUG_ENC
    static int32_t ultimoImpreso = 0;
    if (pos != ultimoImpreso) {
      Serial.printf("enc=%ld (delta=%ld)\n", (long)pos, (long)(pos - ultimoImpreso));
      ultimoImpreso = pos;
    }
#endif
    int32_t pasos = (pos - encUltimo) / PASOS_POR_CLIC;
    if (pasos != 0) {
      encUltimo += pasos * PASOS_POR_CLIC;
      unsigned long dt = ahora - tUltGiro;
      tUltGiro = ahora;
      int mult = (dt < 40) ? 4 : (dt < 90) ? 2 : 1;
      ev.pasosGiro = pasos;
      ev.pasosRapidos = pasos * mult;
    }

    if (bSw.abajo && !bSw.consumido && ahora - bSw.tPress > HOLD_MS) {
      bSw.consumido = true;
      ev.swLongPress = true;
      tUltimoClicEnc = 0;
    }
    if (bSw.evRelease && bSw.consumido) ev.swHoldFin = true;
    if (bSw.evRelease && !bSw.consumido) {
      ev.swClic = true;
      if (tUltimoClicEnc && ahora - tUltimoClicEnc < DOBLE_MS) {
        ev.swDobleClic = true;
        tUltimoClicEnc = 0;
      } else {
        tUltimoClicEnc = ahora;
      }
    }

    return ev;
  }
}

// =====================================================
//  UI Core 1 — SYS.CONSOLE
//    [ barra superior: kaomoji + batería + Miu.OS         ]
//    [ consola de mensajes                                ]
//    [ contenido: SETLIST, NOW PLAYING o TOOLS            ]
//    [ dock inferior (mantener el encoder): CUE | REV | CONFIG ]   (RATE: botones SIG + REV a la vez)
//    Estado base: giro = VOLUMEN, clic = pausa/play, doble clic = siguiente canción. Botón LOOP = menú LOOP.
// =====================================================
// ---------- Orientación (TOOLS > ROT) ----------
// rotIdx: 0 = vertical, 1 = horizontal, 2 = vertical invertido, 3 = horizontal invertido
int rotIdx = 0;
int W = 128;
int H = 160;
constexpr uint32_t TFT_HZ = 32000000;

constexpr int TOP_H    = 24;
constexpr int BOT_H    = 22;
constexpr int LIST_Y   = TOP_H + 2;     // 26
constexpr int ROW_H    = 11;
constexpr int GUT      = 14;
constexpr int GAP      = 24;
int BOT_Y     = 138;                    // 138 vertical / 106 horizontal
int VISIBLE   = 10;                     // 10 filas vertical / 7 horizontal
int TOP_CHARS = (128 - 14 - 4) / 6;
constexpr unsigned long PAUSA_INICIO = 1500;
constexpr unsigned long MS_POR_PIXEL = 30;
constexpr unsigned long EDIT_TIMEOUT_MS  = 4500;
constexpr unsigned long LISTA_TIMEOUT_MS = 12000;

constexpr int OCULTA = -1000;           // fila que no existe en esa orientación

// Vista PROGRESO (Y de cada fila)
constexpr int BAR_X = 6;
int BAR_W = 116;
int PY_TRK = 0, PY_TIT = 0, PY_ART = 0, PY_BAR = 0, PY_TIME = 0;
int PY_RATE = 0, PY_VOL = 0, PY_LOOP = 0, PY_INFO = 0;

// Vista TOOLS (Y de cada fila)
int TY_HDR = 0, TY_BRK = 0, TY_ROT = 0, TY_VIEW = 0, TY_SKIN = 0, TY_BAT = 0, TY_VOLT = 0, TY_SCAN = 0, TY_SALL = 0, TY_HINT = 0;

bool paisaje() { return W > H; }

void aplicarLayout() {
  const bool pa = (rotIdx & 1) != 0;
  W = pa ? 160 : 128;
  H = pa ? 128 : 160;
  BOT_Y = H - BOT_H;
  VISIBLE = (BOT_Y - LIST_Y) / ROW_H;
  TOP_CHARS = (W - 14 - 4) / 6;
  BAR_W = W - 12;
  if (!pa) {
    PY_TRK = LIST_Y + 1;  PY_TIT = LIST_Y + 12; PY_ART = LIST_Y + 23; PY_BAR = LIST_Y + 36; PY_TIME = LIST_Y + 48;
    PY_RATE = LIST_Y + 62; PY_VOL = LIST_Y + 73; PY_LOOP = LIST_Y + 84; PY_INFO = LIST_Y + 98;
    TY_HDR = LIST_Y;      TY_BRK = LIST_Y + 11; TY_ROT = LIST_Y + 22; TY_VIEW = LIST_Y + 33; TY_SKIN = LIST_Y + 44;
    TY_BAT = LIST_Y + 57; TY_VOLT = OCULTA;     TY_SCAN = LIST_Y + 71; TY_SALL = LIST_Y + 82; TY_HINT = LIST_Y + 96;
  } else {
    // horizontal: solo caben 7 filas de 11 px entre la barra superior y el dock
    PY_TRK = OCULTA;      PY_TIT = LIST_Y;      PY_ART = LIST_Y + 11; PY_BAR = LIST_Y + 22; PY_TIME = LIST_Y + 33;
    PY_RATE = LIST_Y + 44; PY_VOL = LIST_Y + 55; PY_LOOP = LIST_Y + 66; PY_INFO = OCULTA;
    // sin título: las 7 filas son BRK, ROT, VIEW, SKIN, BAT, SCAN, ALL
    TY_HDR = OCULTA;      TY_BRK = LIST_Y;      TY_ROT = LIST_Y + 11; TY_VIEW = LIST_Y + 22; TY_SKIN = LIST_Y + 33;
    TY_BAT = LIST_Y + 44; TY_VOLT = OCULTA;     TY_SCAN = LIST_Y + 55; TY_SALL = LIST_Y + 66; TY_HINT = OCULTA;
  }
}

// Paleta cyberpunk
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
// Los colores son variables (no constexpr) para poder cambiar de skin en caliente.
uint16_t C_BG    = 0x0000;
uint16_t C_PANEL = rgb(8, 16, 28);
uint16_t C_GRID  = rgb(0, 50, 70);
uint16_t C_CYAN  = rgb(0, 255, 230);
uint16_t C_TEAL  = rgb(0, 140, 135);
uint16_t C_MAG   = rgb(255, 0, 170);
uint16_t C_YEL   = rgb(255, 225, 0);
uint16_t C_GRN   = rgb(0, 255, 110);
uint16_t C_RED   = rgb(255, 40, 70);
uint16_t C_REDD  = rgb(150, 25, 45);
uint16_t C_TXT   = rgb(200, 225, 235);
uint16_t C_DIM   = rgb(80, 100, 120);

// ---------- Skins ----------
// Una skin son 12 colores RGB888. Se guarda en /skin.txt (texto plano, una línea COLOR=RRGGBB por color) y se
// carga al arrancar. La SD solo la toca Core 0; Core 1 le pide guardar/cargar con cmdSkin.
constexpr int SKIN_N = 12;
uint16_t *const SKIN_PTR[SKIN_N] = {&C_BG, &C_PANEL, &C_GRID, &C_CYAN, &C_TEAL, &C_MAG, &C_YEL, &C_GRN, &C_RED, &C_REDD, &C_TXT, &C_DIM};
const char *const SKIN_KEY[SKIN_N] = {"BG", "PANEL", "GRID", "CYAN", "TEAL", "MAG", "YEL", "GRN", "RED", "REDD", "TXT", "DIM"};
constexpr const char *SKIN_ARCHIVO = "/skin.txt";

struct SkinPreset { const char *nombre; uint8_t c[SKIN_N][3]; };
const SkinPreset SKIN_PRESETS[] = {
  //            BG         PANEL        GRID         CYAN           TEAL           MAG            YEL            GRN            RED           REDD          TXT              DIM
  {"CYBER",  {{0,0,0}, {8,16,28},  {0,50,70},  {0,255,230},   {0,140,135},   {255,0,170},   {255,225,0},   {0,255,110},   {255,40,70},  {150,25,45},  {200,225,235}, {80,100,120}}},
  {"AMBER",  {{0,0,0}, {24,14,4},  {70,40,0},  {255,176,0},   {160,100,0},   {255,90,0},    {255,230,120}, {190,255,60},  {255,50,30},  {140,30,15},  {255,225,170}, {120,90,50}}},
  {"MATRIX", {{0,0,0}, {0,14,4},   {0,60,20},  {0,255,70},    {0,140,45},    {160,255,0},   {220,255,80},  {0,255,140},   {255,60,60},  {140,30,30},  {170,255,190}, {40,110,60}}},
  {"ICE",    {{4,8,16},{10,20,34}, {30,60,100},{120,200,255}, {60,120,190},  {190,150,255}, {255,240,160}, {120,255,210}, {255,90,120}, {150,40,70},  {225,238,255}, {100,120,150}}},
  {"SAKURA", {{12,4,10},{28,10,22},{90,30,70}, {255,150,200}, {190,90,140},  {255,60,150},  {255,220,120}, {150,255,190}, {255,70,90},  {150,30,50},  {255,225,240}, {140,90,115}}},
  {"MONO",   {{0,0,0}, {14,14,14}, {50,50,50}, {255,255,255}, {150,150,150}, {220,220,220}, {255,255,255}, {200,200,200}, {255,80,80},  {140,40,40},  {220,220,220}, {100,100,100}}},
};
constexpr int SKIN_PN = sizeof(SKIN_PRESETS) / sizeof(SKIN_PRESETS[0]);

uint8_t skinRGB[SKIN_N][3] = {{0,0,0}, {8,16,28}, {0,50,70}, {0,255,230}, {0,140,135}, {255,0,170}, {255,225,0}, {0,255,110}, {255,40,70}, {150,25,45}, {200,225,235}, {80,100,120}};
char skinNombre[12] = "CYBER";
int skinPreset = 0;
volatile int cmdSkin = 0;          // 1 = guardar /skin.txt, 2 = recargarlo   (Core 1 -> Core 0)
volatile int skinRes = 0;          // 1 guardada, -1 error al guardar, 2 cargada, -2 no hay skin.txt   (Core 0 -> Core 1)
volatile bool skinPend = false;    // Core 0 dejó una skin nueva en skinRGB[]: Core 1 debe aplicarla

void skinAplicar() {
  for (int i = 0; i < SKIN_N; i++) *SKIN_PTR[i] = rgb(skinRGB[i][0], skinRGB[i][1], skinRGB[i][2]);
}

void skinCargarPreset(int p) {
  skinPreset = ((p % SKIN_PN) + SKIN_PN) % SKIN_PN;
  memcpy(skinRGB, SKIN_PRESETS[skinPreset].c, sizeof skinRGB);
  strncpy(skinNombre, SKIN_PRESETS[skinPreset].nombre, sizeof skinNombre - 1);
  skinNombre[sizeof skinNombre - 1] = 0;
  skinAplicar();
}

constexpr int WAVE_H_MAX = 25;          // alto máx. de la waveform (fila del artista + fila de la barra)
GFXcanvas16 fila(W, ROW_H);
GFXcanvas16 filaW(W, WAVE_H_MAX);
GFXcanvas16 topC(W, TOP_H);
GFXcanvas16 dockC(W, BOT_H);

enum MenuItem : int {
  MENU_PLAYPAUSE = 0,
  MENU_CUE = 1,
  MENU_RATE = 2,
  MENU_VOL = 3,
  MENU_LOOP = 4,
  MENU_TOOLS = 5,
  MENU_REV = 6,
  MENU_COUNT = 7
};

enum Vista { LISTA, PROGRESO, TOOLS };
Vista vista = LISTA;

int menuIdx = MENU_VOL;          // sección activa. MENU_VOL = estado base: el giro del encoder es el volumen
bool editandoParam = false;
// Dock (se abre MANTENIENDO el encoder): CUE, REV, CONFIG
bool dockAbierto = false;
int dockSel = 0;
constexpr int DOCK_N = 3;
constexpr int DOCK_ITEMS[DOCK_N] = {MENU_CUE, MENU_REV, MENU_TOOLS};
unsigned long tEdit = 0;

// Brillo de pantalla (0..100%)
constexpr int BRK_MIN = 5, BRK_MAX = 100, BRK_PASO = 5;
int brilloPct = 55;

// Estado de batería (TP4056 + ADC)
float vBat = 3.00f;
int batPct = 71;
unsigned long tBatPoll = 0;

constexpr int MAX_TRACKS = 360;
constexpr int MAX_ALBUMS = 48;
constexpr int MAX_CUES   = 8;
String tracks[MAX_TRACKS];          // ruta relativa: "Carpeta/archivo.wav" o "archivo.wav"
int8_t trackAlbum[MAX_TRACKS];     // índice en albumNombre[] (-1 = sin carpeta)
String albumNombre[MAX_ALBUMS], albumArtista[MAX_ALBUMS];
int albumCount = 0;
int32_t cueFrames[MAX_TRACKS][MAX_CUES];
int cueSlot = 0;
float bpmBase[MAX_TRACKS];            // BPM del archivo a velocidad 1.00x
bool bpmManual[MAX_TRACKS];           // BPM editado a mano y pendiente de guardar en el .txt
int bpmAplicado10[MAX_TRACKS];        // último BPM detectado/guardado que ya se aplicó (x10)
volatile int bpmDet10[MAX_TRACKS];    // detectado por Core 0 (x10): 0 = pendiente, -1 = falló
int loopDiv = 4;         // índice en LOOP_DEN[] (4 = 1/16)
int loopSub = 0;         // 0 = DIV, 1 = BPM, 2 = tipo de ventana, 3 = ancho de ventana, 4 = SCAN, 5 = nº de granos
int rateSub = 0;         // 0 = RATE, 1 = BIT DEPTH, 2 = SR/N (sample & hold)
int toolSub = 0;         // 0 = brillo, 1 = analizar esta pista, 2 = analizar todas
constexpr int TOOL_COUNT = 6;        // 0 brillo, 1 rotación, 2 vista scrub, 3 skin, 4 analizar pista, 5 analizar todas
int rotSel = 0;                      // rotación elegida mientras se edita (se aplica con el clic)
int scrubView = 0;                   // 0 = barra de progreso, 1 = waveform
const char *const ROT_TXT[4] = {"VERT 0", "HORIZ 90", "VERT 180", "HORIZ 270"};
const char *const VIEW_TXT[2] = {"BAR", "WAVE"};
int fxBits = 16, fxHold = 1;          // bitcrusher (16 bits y hold 1 = sin efecto)
int fxWinTipo = 0, fxWinAmt = 100;    // ventana del loop (0 = OFF) y su ancho en %
int fxScanIdx = 0, fxGrains = 1;      // scan granular: -7..-1 atrás, 0 OFF, 1..7 adelante (SCAN_DEN[]); 1 o 2 granos

int trackCount = 0;
int cursor = 0;
int topIdx = 0;
unsigned long tScroll = 0;
int offAnterior = -1;

bool revFijo = false;           // reversa FIJA (doble clic del encoder en REV)
bool revHoldEnc = false;        // reversa MOMENTÁNEA (encoder mantenido en REV)
unsigned long tRevFijo = 0;

constexpr int VOL_MAX = 200, VOL_PASO = 2;
constexpr int VEL_MIN = 8, VEL_MAX = 280, VEL_PASO = 1;
int volCent = 50; //vol default 
int velCent = 100;

bool scrubbing = false;
bool scrubVinyl = false;
float scrubProg = 0.0f;
int32_t scrubVinylFrame = 0;

EstadoAudio snapUI;

bool needFull = true;
bool needDock = true;
bool needLista = false;
int  needFilaA = -1, needFilaB = -1;
bool topSucio = true;

int32_t kEstado = -1, kBarra = -1, kTiempo = -1, kRate = -1, kVol = -1, kInfo = -1, kLoop = -1;
int32_t kToolSkin = -1;
int32_t kToolBrk = -1, kToolRot = -1, kToolView = -1, kToolBat = -1, kToolVolt = -1, kToolScan = -1, kToolSall = -1, kToolHint = -1;
void invalidarTools() { kToolSkin = kToolBrk = kToolRot = kToolView = kToolBat = kToolVolt = kToolScan = kToolSall = kToolHint = -1; }

// ---------- Brillo PWM y Batería ADC ----------
void aplicarBrillo(int pct) {
  brilloPct = constrain(pct, BRK_MIN, BRK_MAX);
  float norm = brilloPct / 100.0f;
  uint16_t duty = (uint16_t)(norm * norm * 4095.0f + 0.5f);
  if (brilloPct > 0 && duty < 16) duty = 16;
  analogWrite(TFT_BL, duty);
}

// ---------- Pantalla apagada tras inactividad (la música sigue en Core 0) ----------
constexpr unsigned long SLEEP_MS = 30000;   // tiempo sin tocar nada antes de apagar la pantalla
bool pantallaOff = false;
unsigned long tAct = 0;                     // última vez que se tocó algo

void pantallaApagar() {
  pantallaOff = true;
  analogWrite(TFT_BL, 0);                   // el backlight es lo que más consume
  tft.sendCommand(0x28);                    // DISPOFF: la memoria de la pantalla se conserva
}

void pantallaEncender() {
  tft.sendCommand(0x29);                    // DISPON
  aplicarBrillo(brilloPct);
  pantallaOff = false;
  tAct = millis();
  needFull = needDock = topSucio = true;    // repintar todo: el estado pudo cambiar mientras dormía
  offAnterior = -1;
  invalidarTools();
  kEstado = kBarra = kTiempo = kRate = kVol = kInfo = kLoop = -1;
}

void actualizarBateria() {
  unsigned long ahora = millis();
  if (tBatPoll != 0 && ahora - tBatPoll < 1000) return;
  tBatPoll = ahora;

  uint32_t acc = 0;
  constexpr int muestras = 16;
  for (int i = 0; i < muestras; i++) {
    acc += (uint32_t)analogRead(BAT_ADC);
  }
  float raw = acc / (float)muestras;
  float vPin = (raw / 4095.0f) * VREF_ADC;
  float medido = vPin * BAT_DIV_FACTOR * BAT_CAL;

  static bool batInicializada = false;
  if (!batInicializada) {
    vBat = medido;
    batInicializada = true;
  } else {
    vBat = vBat * 0.75f + medido * 0.25f;
  }

  float frac = (vBat - VBATT_MIN) / (VBATT_MAX - VBATT_MIN);
  int nuevoPct = constrain((int)(frac * 100.0f + 0.5f), 0, 100);
  if (nuevoPct != batPct) {
    batPct = nuevoPct;
    topSucio = true;
  }
}

uint16_t colorBateria() {
  if (batPct <= 15) return C_RED;
  if (batPct <= 35) return C_YEL;
  return C_GRN;
}

EstadoAudio leerSnapshot() {
  EstadoAudio copia;
  mutex_enter_blocking(&estadoMtx);
  copia = estadoAudio;
  mutex_exit(&estadoMtx);
  return copia;
}

void empujar(GFXcanvas16 &c, int y) {
  tft.startWrite();
  tft.setAddrWindow(0, y, W, c.height());
  tft.writePixels(c.getBuffer(), (uint32_t)W * c.height());
  tft.endWrite();
}

// Empuja solo las primeras h filas de un canvas más alto (las filas son contiguas: stride = W)
void empujarH(GFXcanvas16 &c, int y, int h) {
  tft.startWrite();
  tft.setAddrWindow(0, y, W, h);
  tft.writePixels(c.getBuffer(), (uint32_t)W * h);
  tft.endWrite();
}

String limpiarTexto(const String &in) {
  static const char TAB[] = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
  String r;
  int n = in.length();
  for (int i = 0; i < n; i++) {
    uint8_t c = (uint8_t)in[i];
    if (c < 0x80) {
      if (c >= 32) r += (char)c;
    } else if (c == 0xC3 && i + 1 < n) {
      uint8_t d = (uint8_t)in[++i];
      if (d >= 0x80 && d <= 0xBF) r += TAB[d - 0x80];
    } else if (c == 0xC2 && i + 1 < n) {
      i++;
    } else if (c == 0xEF && i + 2 < n && (uint8_t)in[i + 1] == 0xBB && (uint8_t)in[i + 2] == 0xBF) {
      i += 2;
    } else if (c == 0xE2 && i + 2 < n) {
      uint8_t d = (uint8_t)in[i + 1], e = (uint8_t)in[i + 2];
      i += 2;
      if (d == 0x80 && (e == 0x98 || e == 0x99)) r += '\'';
      else if (d == 0x80 && (e == 0x9C || e == 0x9D)) r += '"';
      else if (d == 0x80 && (e == 0x93 || e == 0x94)) r += '-';
      else r += '?';
    } else if (c >= 0xC0) {
      while (i + 1 < n && ((uint8_t)in[i + 1] & 0xC0) == 0x80) i++;
      r += '?';
    }
  }
  r.trim();
  return r;
}

String titulo(int idx) {
  if (idx < 0 || idx >= trackCount) return String("");
  String s = tracks[idx];
  int sl = s.lastIndexOf('/');
  if (sl >= 0) s.remove(0, sl + 1);
  if (s.length() > 4) s.remove(s.length() - 4);
  return limpiarTexto(s);
}

String artistaAlbum(int idx) {
  if (idx < 0 || idx >= trackCount) return String("");
  int a = trackAlbum[idx];
  if (a < 0 || a >= albumCount) return String("");
  String r = albumArtista[a];
  if (r.length() && albumNombre[a].length()) r += " - ";
  r += albumNombre[a];
  return r;
}

void initCues() {
  for (int t = 0; t < MAX_TRACKS; t++) {
    for (int c = 0; c < MAX_CUES; c++) {
      cueFrames[t][c] = -1;
    }
    bpmBase[t] = 120.0f;
    bpmManual[t] = false;
    bpmAplicado10[t] = 0;
  }
}

char topMsg[32] = "";
int topLen = 0, topTyped = 0;
unsigned long tTopChar = 0, tToast = 0;
bool idleHecho = false;

void toast(const char *m, bool instantaneo = false) {
  strncpy(topMsg, m, sizeof(topMsg) - 1);
  topMsg[sizeof(topMsg) - 1] = 0;
  topLen = (int)strlen(topMsg);
  if (topLen > TOP_CHARS) { topLen = TOP_CHARS; topMsg[topLen] = 0; }
  topTyped = instantaneo ? topLen : 0;
  tToast = millis();
  idleHecho = false;
  topSucio = true;
}

void toastf(bool instantaneo, const char *fmt, ...) {
  char b[40];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  toast(b, instantaneo);
}

const char *kaomoji(int f) {
  if (scrubbing && scrubVinyl) return f ? "~(o_O)~" : "~(O_o)~";
  if (scrubbing)               return f ? "(o_O)?" : "(O_o)?";
  if (snapUI.enReversa)        return f ? "<(@_@)" : "<(@o@)";
  if (snapUI.pausado)          return f ? "(-_-)zZ" : "(-_-)Zz";
  if (volCent > 100)           return f ? "(>_<)!" : "(>o<)!";
  return f ? "\\(^o^)/" : "/(^o^)\\";
}

void dibujarIndicadorBat(int x, int y) {
  uint16_t col = colorBateria();
  topC.drawRect(x, y, 16, 8, C_TXT);
  topC.fillRect(x + 16, y + 2, 2, 4, C_TXT);
  int wFill = constrain((int)((batPct / 100.0f) * 12.0f + 0.5f), 0, 12);
  if (wFill > 0) topC.fillRect(x + 2, y + 2, wFill, 4, col);
}

void dibujarTop(int f) {
  uint16_t colK = scrubbing ? C_YEL : snapUI.enReversa ? C_RED : snapUI.pausado ? C_DIM : C_CYAN;
  topC.fillScreen(C_PANEL);
  topC.setTextSize(1);
  topC.setTextWrap(false);

  topC.setTextColor(colK);
  topC.setCursor(4, 3);
  topC.print(kaomoji(f));

  dibujarIndicadorBat(W - 4 - 18 - 4 * 6, 3);
  topC.setTextColor(colorBateria());
  topC.setCursor(W - 4 - 4 * 6, 3);
  topC.printf("%3d%%", batPct);

  topC.setTextColor(C_MAG);
  topC.setCursor(4, 14);
  topC.print('>');
  topC.setTextColor(C_TXT);
  topC.setCursor(14, 14);
  for (int i = 0; i < topTyped; i++) topC.write((uint8_t)topMsg[i]);
  if (f == 0 || topTyped < topLen) topC.fillRect(14 + topTyped * 6, 14, 5, 8, C_CYAN);

  topC.drawFastHLine(0, TOP_H - 1, W, snapUI.enReversa ? C_RED : C_MAG);
  empujar(topC, 0);
}

void actualizarTop() {
  unsigned long ahora = millis();
  if (topTyped < topLen && ahora - tTopChar >= 25) {
    tTopChar = ahora;
    topTyped++;
    topSucio = true;
  }
  if (!idleHecho && topTyped >= topLen && ahora - tToast > 6000 && trackCount > 0) {
    char b[40];
    String t = titulo(snapUI.trackActual);
    snprintf(b, sizeof b, "NOW %s", t.substring(0, 13).c_str());
    toast(b, false);
    idleHecho = true;
  }
  static int fPrev = -1;
  int f = (int)((ahora / 500) & 1);
  if (f != fPrev) { fPrev = f; topSucio = true; }
  if (topSucio) {
    topSucio = false;
    dibujarTop(f);
  }
}

void dibujarDock() {
  const int slotW = W / DOCK_N;
  const int xOff  = (W - slotW * DOCK_N) / 2;
  const uint16_t borde = snapUI.enReversa ? C_RED : C_CYAN;
  dockC.fillScreen(C_PANEL);
  dockC.drawFastHLine(0, 0, W, borde);

  for (int i = 0; i < DOCK_N; i++) {
    const int item = DOCK_ITEMS[i];
    int x0 = xOff + i * slotW;
    bool sel = dockAbierto && (i == dockSel);      // en el estado base (volumen) no hay nada resaltado
    bool ed = sel && editandoParam;
    uint16_t fg = sel ? C_BG : (snapUI.enReversa ? C_REDD : C_TEAL);
    if (sel) dockC.fillRoundRect(x0 + 1, 3, slotW - 2, BOT_H - 6, 3, ed ? C_CYAN : C_MAG);

    int cx = x0 + slotW / 2;
    int cy = 1 + (BOT_H - 1) / 2;

    if (item == MENU_CUE) {
      dockC.drawFastVLine(cx - 4, cy - 5, 11, fg);
      dockC.fillTriangle(cx - 3, cy - 5, cx + 5, cy - 2, cx - 3, cy + 1, fg);
    } else if (item == MENU_REV) {
      const uint16_t cr = (!sel && snapUI.enReversa) ? C_RED : fg;   // rojo mientras la reversa está activa
      dockC.fillTriangle(cx + 1, cy - 5, cx + 1, cy + 5, cx - 5, cy, cr);
      dockC.fillTriangle(cx + 7, cy - 5, cx + 7, cy + 5, cx + 1, cy, cr);
    } else if (item == MENU_RATE) {
      dockC.setTextSize(1);
      dockC.setTextWrap(false);
      dockC.setTextColor(fg);
      dockC.setCursor(cx - 6, cy - 3);
      dockC.print("Hz");
    } else if (item == MENU_TOOLS) {
      dockC.drawRect(cx - 4, cy - 4, 9, 9, fg);
      dockC.fillRect(cx - 2, cy - 2, 5, 5, fg);
      dockC.drawFastVLine(cx, cy - 6, 3, fg);
      dockC.drawFastVLine(cx, cy + 4, 3, fg);
      dockC.drawFastHLine(cx - 6, cy, 3, fg);
      dockC.drawFastHLine(cx + 4, cy, 3, fg);
    }
  }
  empujar(dockC, BOT_Y);
}

void pintarFila(int y, const String &n, uint16_t fondo, uint16_t texto, bool scroll, int offsetPx,
                int gut, char marca, uint16_t colMarca, char sufijo = 0) {
  fila.fillScreen(fondo);
  fila.setTextWrap(false);
  fila.setTextSize(1);
  fila.setTextColor(texto);
  const int chars = (W - gut - (sufijo ? 10 : 0)) / 6;

  if (scroll && (int)n.length() > chars) {
    int ancho = n.length() * 6;
    fila.setCursor(gut - offsetPx, 2);
    fila.print(n);
    fila.setCursor(gut - offsetPx + ancho + GAP, 2);
    fila.print(n);
  } else {
    fila.setCursor(gut, 2);
    fila.print(n.substring(0, chars));
  }
  if (gut > 4) {
    fila.fillRect(0, 0, gut, ROW_H, fondo);
    if (marca) {
      fila.setTextColor(colMarca);
      fila.setCursor(2, 2);
      fila.write((uint8_t)marca);
    }
  }
  if (sufijo) {
    fila.fillRect(W - 10, 0, 10, ROW_H, fondo);
    fila.setTextColor(texto);
    fila.setCursor(W - 8, 2);
    fila.write((uint8_t)sufijo);
  }
  empujar(fila, y);
}

constexpr int ENT_BACK  = -1;
constexpr int ENT_ALBUM = 1000;
int16_t entradas[MAX_TRACKS + MAX_ALBUMS + 2];
int entradasN = 0;
int listaAlbum = -1;

void construirEntradas() {
  entradasN = 0;
  if (listaAlbum < 0) {
    bool visto[MAX_ALBUMS];
    for (int a = 0; a < MAX_ALBUMS; a++) visto[a] = false;
    for (int i = 0; i < trackCount; i++) {
      int a = trackAlbum[i];
      if (a < 0) entradas[entradasN++] = i;
      else if (a < MAX_ALBUMS && !visto[a]) { visto[a] = true; entradas[entradasN++] = ENT_ALBUM + a; }
    }
  } else {
    entradas[entradasN++] = ENT_BACK;
    for (int i = 0; i < trackCount; i++) if (trackAlbum[i] == listaAlbum) entradas[entradasN++] = i;
  }
}

int posDeEntrada(int e) {
  for (int i = 0; i < entradasN; i++) if (entradas[i] == e) return i;
  return 0;
}

String textoEntrada(int e) {
  if (e == ENT_BACK) return String(".. BACK");
  if (e >= ENT_ALBUM) {
    int a = e - ENT_ALBUM;
    if (a >= albumCount) return String("");
    return albumNombre[a].length() ? albumNombre[a] : String("ALBUM");
  }
  return titulo(e);
}

bool entradaSuena(int e) {
  int t = snapUI.trackActual;
  if (e == ENT_BACK) return false;
  if (e >= ENT_ALBUM) return (t >= 0 && t < trackCount && trackAlbum[t] == e - ENT_ALBUM);
  return e == t;
}

void dibujarFila(int slot, int pos, int offsetPx) {
  const int y = LIST_Y + slot * ROW_H;
  if (pos < 0 || pos >= entradasN) {
    pintarFila(y, String(""), C_BG, C_TXT, false, 0, GUT, 0, 0);
    return;
  }
  const int e = entradas[pos];
  const bool suena = entradaSuena(e);
  const bool cur   = (pos == cursor);
  const bool esAlb = (e >= ENT_ALBUM);
  uint16_t fondo = C_BG;
  uint16_t texto = suena ? C_CYAN : (esAlb ? C_YEL : (e == ENT_BACK ? C_DIM : C_TXT));
  uint16_t marca = C_GRN;
  if (cur) { fondo = C_MAG; texto = C_BG; marca = C_BG; }
  pintarFila(y, textoEntrada(e), fondo, texto, cur, offsetPx, GUT, suena ? '\x10' : 0, marca, esAlb ? '>' : 0);
}

void dibujarLista() {
  for (int s = 0; s < VISIBLE; s++) dibujarFila(s, topIdx + s, 0);
}

void repintarIdx(int idx) {
  int s = idx - topIdx;
  if (s >= 0 && s < VISIBLE) dibujarFila(s, idx, 0);
}

bool ajustarTop() {
  if (cursor >= topIdx && cursor < topIdx + VISIBLE) return false;
  topIdx = constrain(cursor - VISIBLE / 2, 0, max(0, entradasN - VISIBLE));
  return true;
}

void marcarFila(int idx) {
  if (idx < 0) return;
  if (needFilaA < 0 || needFilaA == idx) needFilaA = idx;
  else if (needFilaB < 0 || needFilaB == idx) needFilaB = idx;
  else needLista = true;
}

void toastEntrada(int e) {
  if (e == ENT_BACK) toast("BACK <", true);
  else if (e >= ENT_ALBUM) toastf(true, "ALBUM %.10s >", albumNombre[e - ENT_ALBUM].c_str());
  else toastf(true, "SEL %02d/%02d", e + 1, trackCount);
}

void moverCursor(int nuevo) {
  if (entradasN == 0) return;
  int viejo = cursor;
  cursor = ((nuevo % entradasN) + entradasN) % entradasN;
  tScroll = millis();
  offAnterior = -1;
  if (ajustarTop()) needLista = true;
  else { marcarFila(viejo); marcarFila(cursor); }
  toastEntrada(entradas[cursor]);
}

void abrirLista() {
  int t = snapUI.trackActual;
  listaAlbum = (t >= 0 && t < trackCount) ? trackAlbum[t] : -1;
  construirEntradas();
  cursor = posDeEntrada(t);
  topIdx = 0;
  ajustarTop();
  tScroll = millis();
  offAnterior = -1;
  needLista = true;
}

void entrarAlbum(int a) {
  listaAlbum = a;
  construirEntradas();
  cursor = (entradasN > 1) ? 1 : 0;
  topIdx = 0;
  ajustarTop();
  tScroll = millis();
  offAnterior = -1;
  needLista = true;
  toastf(true, "ALBUM %.11s", albumNombre[a].c_str());
}

void subirNivel() {
  int a = listaAlbum;
  listaAlbum = -1;
  construirEntradas();
  cursor = posDeEntrada(ENT_ALBUM + a);
  topIdx = 0;
  ajustarTop();
  tScroll = millis();
  offAnterior = -1;
  needLista = true;
  toast("BACK <", true);
}

void filaEstado() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  char t[24];
  snprintf(t, sizeof t, "TRK %02d/%02d", snapUI.trackActual + 1, trackCount);
  fila.setTextColor(C_DIM);
  fila.setCursor(4, 1);
  fila.print(t);

  const char *tag; uint16_t c;
  if (scrubbing && scrubVinyl) { tag = "VINYL"; c = C_MAG; }
  else if (scrubbing)        { tag = "SCRUB"; c = C_YEL; }
  else if (snapUI.enReversa) { tag = "<<REV"; c = C_RED; }
  else if (snapUI.pausado)   { tag = "PAUSA"; c = C_YEL; }
  else                       { tag = "PLAY";  c = C_GRN; }
  fila.setTextColor(c);
  fila.setCursor(W - 4 - ((int)strlen(tag) + 2) * 6, 1);
  fila.print('[');
  fila.print(tag);
  fila.print(']');
  empujar(fila, PY_TRK);
}

// La waveform se muestra siempre que VIEW = WAVE (no solo en scrub)
bool ondaVisible() {
  return scrubView == 1 && snapUI.tieneWav && ondaTrack == snapUI.trackActual;
}

// ---- Zoom de la waveform (x1..x5): REV dentro del menú CUE ----
int wzoom = 1;
constexpr int32_t ZOOM_MIN_FRAMES = 16384;
bool zoomCtx()    { return scrubView == 1 && menuIdx == MENU_CUE && snapUI.tieneWav; }
bool zoomActivo() { return zoomCtx() && wzoom > 1; }
bool zoomListo()  { return zoomActivo() && zoomTrack == snapUI.trackActual && zoomSpan > 0; }
bool enZoom(int32_t f) { return f >= zoomIni && f < zoomIni + zoomSpan; }

// Ventana en frames de cada nivel: de la pista entera (x1) a ~16k frames (x5), progresión geométrica
int32_t zoomSpanDeseado() {
  const int32_t total = max((int32_t)1, snapUI.totalFrames);
  const int32_t minS = min(total, ZOOM_MIN_FRAMES);
  const float r = powf((float)minS / (float)total, (wzoom - 1) / 4.0f);
  return constrain((int32_t)((float)total * r), minS, total);
}

int xZoom(int32_t f) {
  const int32_t sp = (zoomSpan > 0) ? zoomSpan : 1;
  return (int)(((int64_t)(f - zoomIni) * (BAR_W - 1)) / sp);
}

// Waveform grande: ocupa la fila del artista + la de la barra (25 px en vertical, 22 en horizontal)
bool ondaGrande() { return (zoomListo() || ondaVisible()) && PY_ART > 0 && PY_TIME > PY_ART; }
int ondaAlto() { return constrain(PY_TIME - PY_ART, ROW_H, WAVE_H_MAX); }

// norm = true: la altura se normaliza al pico más alto de la pista (una pista baja también llena la altura)
void dibujarPicos(GFXcanvas16 &cv, int hh, const volatile uint8_t *pk, int lleno, uint16_t col, bool norm) {
  const int mid = hh / 2;
  int ref = 255;
  if (norm) {
    int mx = 0;
    for (int i = 0; i < ONDA_N; i++) if (pk[i] > mx) mx = pk[i];
    ref = (mx < 24) ? 24 : mx;
  }
  for (int x = 0; x < BAR_W; x++) {
    const int p = pk[(x * ONDA_N) / BAR_W];
    int h = (int)(sqrtf((float)p / (float)ref) * mid + 0.5f);   // raíz: las partes suaves también se ven
    if (h > mid) h = mid;
    cv.drawFastVLine(BAR_X + x, mid - h, 2 * h + 1, (x < lleno) ? col : C_TEAL);
  }
  cv.drawFastVLine(BAR_X + constrain(lleno, 0, BAR_W - 1), 0, hh, C_TXT);   // cabezal
}

void filaBarra(int lleno, uint16_t col, int lA, int lB) {
  const bool grande = ondaGrande();
  GFXcanvas16 &cv = grande ? filaW : fila;
  const int hh = grande ? ondaAlto() : ROW_H;
  cv.fillScreen(C_BG);
  if (zoomListo()) {
    dibujarPicos(cv, hh, ondaZoomPico, lleno, col, false);
    char z[4];
    snprintf(z, sizeof z, "x%d", wzoom);
    cv.setTextSize(1);
    cv.setTextWrap(false);
    cv.setTextColor(C_YEL);
    cv.setCursor(BAR_X + 1, 2);
    cv.print(z);
  } else if (ondaVisible()) {
    dibujarPicos(cv, hh, ondaPico, lleno, col, true);
  } else {
    cv.drawRect(BAR_X - 1, 0, BAR_W + 2, hh, C_TEAL);
    for (int x = 0; x + 4 <= BAR_W; x += 5) {
      cv.fillRect(BAR_X + x, 2, 4, hh - 4, (x < lleno) ? col : C_GRID);
    }
  }
  int trk = snapUI.trackActual;
  if (snapUI.tieneWav && trk >= 0 && trk < MAX_TRACKS && snapUI.totalFrames > 0) {
    for (int c = 0; c < MAX_CUES; c++) {
      int32_t cf = cueFrames[trk][c];
      if (cf >= 0) {
        if (zoomListo() && !enZoom(cf)) continue;
        int cx = BAR_X + constrain(zoomListo() ? xZoom(cf) : (int)((float)cf / snapUI.totalFrames * (BAR_W - 1)), 0, BAR_W - 1);
        uint16_t mcol = (c == cueSlot && menuIdx == MENU_CUE) ? C_YEL : C_MAG;
        cv.drawFastVLine(cx, 1, hh - 2, mcol);
      }
    }
  }
  if (lA >= 0) {
    int a = BAR_X + lA, b = BAR_X + max(lA, lB);
    cv.drawFastHLine(a, 0, b - a + 1, C_GRN);
    cv.drawFastHLine(a, hh - 1, b - a + 1, C_GRN);
    cv.drawFastVLine(a, 0, hh, C_GRN);
    cv.drawFastVLine(b, 0, hh, C_GRN);
  }
  if (grande) empujarH(cv, PY_ART, hh);
  else        empujar(cv, PY_BAR);
}

void filaTiempo(const char *t, uint16_t col) {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  fila.setTextColor(col);
  fila.setCursor(BAR_X, 1);
  fila.print(t);

  if (snapUI.tieneWav) {
    int trk = snapUI.trackActual;
    bool tieneCue = (trk >= 0 && trk < MAX_TRACKS && cueFrames[trk][cueSlot] >= 0);
    char cb[12];
    snprintf(cb, sizeof cb, "C%d:%s", cueSlot + 1, tieneCue ? "SET" : "---");
    fila.setTextColor(tieneCue ? C_MAG : C_DIM);
    fila.setCursor(W - BAR_X - 6 * 6, 1);
    fila.print(cb);
  }
  empujar(fila, PY_TIME);
}

void filaGauge(int y, const char *label, float frac, float marca, uint16_t col,
               bool foco, bool edit, const char *valor, bool activo) {
  const int gx = 34, gw = W - 70;
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  if (edit) fila.fillRect(2, 0, 28, 10, C_CYAN);
  fila.setTextColor(edit ? C_BG : (foco ? C_YEL : C_DIM));
  fila.setCursor(4, 1);
  fila.print(label);

  fila.drawRect(gx, 1, gw, 8, activo ? C_TEAL : C_GRID);
  if (activo) {
    int lleno = constrain((int)(frac * (gw - 2)), 0, gw - 2);
    if (lleno > 0) fila.fillRect(gx + 1, 2, lleno, 6, col);
    int m = gx + 1 + constrain((int)(marca * (gw - 2)), 0, gw - 3);
    fila.drawFastVLine(m, 0, 10, C_MAG);
  }
  fila.setTextColor(edit ? C_CYAN : (activo ? C_TXT : C_DIM));
  fila.setCursor(W - 32, 1);
  fila.print(valor);
  empujar(fila, y);
}

void filaInfo() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  char t[28];

  if (!snapUI.tieneWav) {
    fila.setTextColor(C_DIM);
    fila.setCursor(4, 1);
    fila.print("MP3 // RATE FIXED");
    empujar(fila, PY_INFO);
    return;
  }
  if (snapUI.analizando) {
    fila.setTextColor(C_YEL);
    fila.setCursor(4, 1);
    snprintf(t, sizeof t, "ANALYZING BPM %d%%", snapUI.anPct);
    fila.print(t);
    empujar(fila, PY_INFO);
    return;
  }

  const bool ed = (menuIdx == MENU_RATE && editandoParam);
  const bool eBit = ed && rateSub == 1, eHold = ed && rateSub == 2;

  fila.setTextColor(C_DIM);
  fila.setCursor(4, 1);
  snprintf(t, sizeof t, "%uHz", (unsigned)snapUI.rateActual);
  fila.print(t);

  if (eBit) fila.fillRect(52, 0, 34, 10, C_CYAN);
  fila.setTextColor(eBit ? C_BG : (fxBits < 16 ? C_YEL : C_DIM));
  fila.setCursor(54, 1);
  snprintf(t, sizeof t, "BIT%2d", fxBits);
  fila.print(t);

  if (eHold) fila.fillRect(90, 0, 34, 10, C_CYAN);
  fila.setTextColor(eHold ? C_BG : (fxHold > 1 ? C_YEL : C_DIM));
  fila.setCursor(92, 1);
  snprintf(t, sizeof t, "SR/%d", fxHold);
  fila.print(t);
  empujar(fila, PY_INFO);
}

float bpmBaseActual() {
  int t = snapUI.trackActual;
  return (t >= 0 && t < MAX_TRACKS) ? bpmBase[t] : 120.0f;
}

int bpmEfectivo10() {
  return (int)(bpmBaseActual() * velCent / 100.0f * 10.0f + 0.5f);
}

void filaLoop(bool foco, bool edit) {
  const int bp = bpmEfectivo10();
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  if (edit) fila.fillRect(2, 0, 28, 10, C_CYAN);
  fila.setTextColor(edit ? C_BG : (foco ? C_YEL : C_DIM));
  fila.setCursor(4, 1);
  fila.print("LOOP");

  if (!snapUI.tieneWav) {
    fila.setTextColor(C_DIM);
    fila.setCursor(34, 1);
    fila.print("N/A (MP3)");
    empujar(fila, PY_LOOP);
    return;
  }
  const bool on = snapUI.loopActivo;
  const bool eDiv = edit && loopSub == 0, eBpm = edit && loopSub == 1, eWin = edit && loopSub >= 2;

  if (eDiv) fila.fillRect(32, 0, 34, 10, C_CYAN);
  fila.setTextColor(eDiv ? C_BG : (on ? C_GRN : C_TXT));
  fila.setCursor(34, 1);
  fila.print(LOOP_TXT[loopDiv]);

  char b[10];
  snprintf(b, sizeof b, "%d.%d", bp / 10, bp % 10);
  if (eBpm) fila.fillRect(66, 0, 32, 10, C_CYAN);
  fila.setTextColor(eBpm ? C_BG : C_TXT);
  fila.setCursor(68, 1);
  fila.print(b);

  char w[8], sc[8];
  if (fxScanIdx == 0) snprintf(sc, sizeof sc, "SCN");
  else                snprintf(sc, sizeof sc, "%c%d", fxScanIdx > 0 ? '>' : '<', SCAN_DEN[abs(fxScanIdx) - 1]);
  if (edit && loopSub == 3)      snprintf(w, sizeof w, "%d%%", fxWinAmt);
  else if (edit && loopSub == 4) snprintf(w, sizeof w, "%s", sc);
  else if (edit && loopSub == 5) snprintf(w, sizeof w, "G%d", fxGrains);
  else if (fxScanIdx != 0)       snprintf(w, sizeof w, "%s", sc);       // con scan activo la celda muestra el scan
  else                           snprintf(w, sizeof w, "%s", WIN_TXT[fxWinTipo]);
  if (eWin) fila.fillRect(98, 0, 28, 10, C_CYAN);
  fila.setTextColor(eWin ? C_BG : ((fxWinTipo || fxScanIdx) ? C_MAG : C_DIM));
  fila.setCursor(100, 1);
  fila.print(w);
  empujar(fila, PY_LOOP);
}

void pintarTitulo(int off) {
  pintarFila(PY_TIT, titulo(snapUI.trackActual), C_BG, C_CYAN, true, off, 4, 0, 0);
}

void pintarArtista(int off) {
  pintarFila(PY_ART, artistaAlbum(snapUI.trackActual), C_BG, C_MAG, true, off, 4, 0, 0);
}

void pintarProgreso(bool todo) {
  if (todo) {
    kEstado = kBarra = kTiempo = kRate = kVol = kInfo = kLoop = -1;
    if (!paisaje()) {
      tft.drawFastHLine(8, PY_RATE - 3, W - 16, C_GRID);
      tft.drawFastHLine(8, PY_INFO - 3, W - 16, C_GRID);
    }
  }

  {
    static bool grandeAntes = false;
    const bool g = ondaGrande();
    if (g != grandeAntes) {
      grandeAntes = g;
      kBarra = -1;
      if (!g) { tft.fillRect(0, PY_ART, W, PY_BAR - PY_ART, C_BG); pintarArtista(0); }
    }
  }

  int32_t ke = (scrubbing ? (scrubVinyl ? 5 : 4) : snapUI.enReversa ? 3 : snapUI.pausado ? 2 : 1) * 1000 + snapUI.trackActual;
  if (PY_TRK > 0 && ke != kEstado) { kEstado = ke; filaEstado(); }

  float p = scrubbing ? scrubProg : snapUI.progreso;
  int lleno = constrain((int)(p * BAR_W), 0, BAR_W);
  int lA = -1, lB = -1;
  if (snapUI.loopActivo && snapUI.totalFrames > 0) {
    lA = constrain((int)((float)snapUI.loopIni / snapUI.totalFrames * (BAR_W - 1)), 0, BAR_W - 1);
    lB = constrain((int)((float)snapUI.loopFin / snapUI.totalFrames * (BAR_W - 1)), 0, BAR_W - 1);
  }
  if (zoomListo()) {
    const int32_t pf = scrubbing ? (int32_t)(scrubProg * (float)snapUI.totalFrames) : snapUI.frameActual;
    lleno = constrain(xZoom(pf), 0, BAR_W - 1);
    lA = lB = -1;
    if (snapUI.loopActivo && snapUI.loopFin >= zoomIni && snapUI.loopIni < zoomIni + zoomSpan) {
      lA = (snapUI.loopIni < zoomIni) ? 0 : constrain(xZoom(snapUI.loopIni), 0, BAR_W - 1);
      lB = (snapUI.loopFin >= zoomIni + zoomSpan) ? BAR_W - 1 : constrain(xZoom(snapUI.loopFin), 0, BAR_W - 1);
    }
  }
  {
    static int32_t kzPrev = -1;
    const int32_t kzNow = zoomListo() ? (wzoom * 1000 + (int32_t)(zoomSeq & 0xFF)) : 0;
    if (kzNow != kzPrev) { kzPrev = kzNow; kBarra = -1; }
  }
  int32_t kb = (lleno << 8) ^ (cueSlot << 4) ^ (menuIdx == MENU_CUE ? 8 : 0)
             ^ (scrubbing ? 1 : 0) ^ (scrubVinyl ? 16 : 0) ^ (snapUI.enReversa ? 2 : 0)
             ^ ((lA + 1) << 17) ^ ((lB + 1) << 24) ^ (ondaVisible() ? (1 << 30) : 0);
  if (kb != kBarra) {
    kBarra = kb;
    filaBarra(lleno, scrubbing ? (scrubVinyl ? C_MAG : C_YEL) : (snapUI.enReversa ? C_RED : C_CYAN), lA, lB);
  }

  char t[32];
  uint32_t kt;
  int trk = snapUI.trackActual;
  bool tieneCue = (trk >= 0 && trk < MAX_TRACKS && cueFrames[trk][cueSlot] >= 0);
  if (snapUI.tieneWav) {
    uint32_t T = snapUI.segTotal;
    uint32_t s = scrubbing ? (uint32_t)(scrubProg * T) : snapUI.seg;
    kt = (T << 15) ^ (s << 5) ^ ((uint32_t)cueSlot << 2) ^ (tieneCue ? 2u : 0u) ^ (scrubbing ? 1u : 0u);
    snprintf(t, sizeof t, "%02u:%02u/%02u:%02u",
             (unsigned)(s / 60), (unsigned)(s % 60),
             (unsigned)(T / 60), (unsigned)(T % 60));
  } else {
    uint32_t pct = (uint32_t)(p * 100.0f);
    kt = 0x80000000u | pct;
    snprintf(t, sizeof t, "%3lu%%", (unsigned long)pct);
  }
  if ((int32_t)kt != kTiempo) {
    kTiempo = (int32_t)kt;
    filaTiempo(t, scrubbing ? (scrubVinyl ? C_MAG : C_YEL) : C_TXT);
  }

  bool fR = (menuIdx == MENU_RATE), eR = fR && editandoParam;
  int32_t kr = velCent * 16 + (fR ? 1 : 0) + (eR ? 2 : 0) + (snapUI.tieneWav ? 4 : 0) + ((eR && rateSub) ? 8 : 0);
  if (kr != kRate) {
    kRate = kr;
    char v[12];
    if (snapUI.tieneWav) snprintf(v, sizeof v, "%d.%02dx", velCent / 100, velCent % 100);
    else                 snprintf(v, sizeof v, " N/A");
    filaGauge(PY_RATE, "RATE", (velCent - VEL_MIN) / (float)(VEL_MAX - VEL_MIN),
              (100 - VEL_MIN) / (float)(VEL_MAX - VEL_MIN), C_CYAN, fR, eR && rateSub == 0, v, snapUI.tieneWav);
  }
  bool fV = (menuIdx == MENU_VOL), eV = fV;       // estado base: el giro del encoder es el volumen
  int32_t kv = volCent * 8 + (fV ? 1 : 0) + (eV ? 2 : 0);
  if (kv != kVol) {
    kVol = kv;
    char v[12];
    snprintf(v, sizeof v, "%3d%%", volCent);
    filaGauge(PY_VOL, "VOL ", volCent / (float)VOL_MAX, 100 / (float)VOL_MAX,
              volCent > 100 ? C_RED : C_GRN, fV, eV, v, true);
  }

  {
    bool fL = (menuIdx == MENU_LOOP), eL = fL && editandoParam;
    uint32_t klu = ((uint32_t)bpmEfectivo10() << 12) ^ ((uint32_t)loopDiv << 8) ^ ((uint32_t)loopSub << 6)
                 ^ (fL ? 1u : 0u) ^ (eL ? 2u : 0u) ^ (snapUI.loopActivo ? 4u : 0u) ^ (snapUI.tieneWav ? 8u : 0u)
                 ^ ((uint32_t)(fxWinTipo * 11 + fxWinAmt / 10) << 25)
                 ^ ((uint32_t)(fxScanIdx + 5) * 2654435761u) ^ ((uint32_t)fxGrains * 40503u) ^ ((uint32_t)loopSub * 97u);
    int32_t kl = (int32_t)klu;
    if (kl != kLoop) { kLoop = kl; filaLoop(fL, eL); }
  }

  uint32_t kiu;
  if (snapUI.analizando) {
    kiu = 0x80000000u | (uint32_t)snapUI.anPct;
  } else {
    const bool edC = (menuIdx == MENU_RATE && editandoParam);
    kiu = ((uint32_t)snapUI.rateActual * 2u + (snapUI.tieneWav ? 1u : 0u))
        ^ ((uint32_t)fxBits << 18) ^ ((uint32_t)(fxHold - 1) << 23)
        ^ ((uint32_t)(edC ? rateSub + 1 : 0) << 28);
  }
  int32_t ki = (int32_t)kiu;
  if (PY_INFO > 0 && ki != kInfo) { kInfo = ki; filaInfo(); }
}

void filaToolsHeader() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  fila.setTextColor(C_MAG);
  fila.setCursor(4, 1);
  fila.print("MIU.miu");
  fila.setTextColor(C_DIM);
  fila.setCursor(W - 4 - 8 * 6, 1);
  fila.print("PWR & LCD");
  empujar(fila, TY_HDR);
}

void filaToolsBateria() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  uint16_t col = colorBateria();

  fila.setTextColor(C_TXT);
  fila.setCursor(4, 1);
  fila.print("BAT");

  const int bx = 26, bw = 38;
  fila.drawRect(bx, 1, bw, 8, C_TEAL);
  int lleno = constrain((int)((batPct / 100.0f) * (bw - 2)), 0, bw - 2);
  if (lleno > 0) fila.fillRect(bx + 1, 2, lleno, 6, col);

  fila.setTextColor(col);
  fila.setCursor(68, 1);
  fila.printf("%3d%%", batPct);
  int mv = (int)(vBat * 1000.0f + 0.5f);
  char v[10];
  snprintf(v, sizeof v, "%d.%02dV", mv / 1000, (mv % 1000) / 10);
  fila.setTextColor(C_DIM);
  fila.setCursor(96, 1);
  fila.print(v);
  empujar(fila, TY_BAT);
}

void filaToolsVoltaje() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  char b[28];
  int mv = (int)(vBat * 1000.0f + 0.5f);
  snprintf(b, sizeof b, "CELL %d.%02dV  (GP26)", mv / 1000, (mv % 1000) / 10);
  fila.setTextColor(C_DIM);
  fila.setCursor(4, 1);
  fila.print(b);
  empujar(fila, TY_VOLT);
}

void filaToolsHint() {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  fila.setTextColor(C_DIM);
  fila.setCursor(4, 1);
  if (!editandoParam)    fila.print("CLK=EDIT  TURN=OPT");
  else if (toolSub <= 2) fila.print("TURN=ADJ  SIG=NEXT");
  else if (toolSub == 3) fila.print("TURN=SET  CLK=EDIT");
  else                   fila.print("CLK=GO  SIG=NEXT");
  empujar(fila, TY_HINT);
}

void filaToolsScan(int y, const char *label, const char *texto, bool foco, bool edit, uint16_t col) {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  if (edit) fila.fillRect(2, 0, 28, 10, C_CYAN);
  fila.setTextColor(edit ? C_BG : (foco ? C_YEL : C_DIM));
  fila.setCursor(4, 1);
  fila.print(label);
  fila.setTextColor(col);
  fila.setCursor(34, 1);
  fila.print(texto);
  empujar(fila, y);
}

int32_t hashTxt(const char *s, int32_t h) {
  while (*s) h = h * 31 + (uint8_t)*s++;
  return h;
}

void pintarTools(bool todo) {
  if (todo) {
    invalidarTools();
    if (TY_HDR > 0) filaToolsHeader();
    if (!paisaje()) {
      tft.drawFastHLine(8, TY_BAT - 2, W - 16, C_GRID);
      tft.drawFastHLine(8, TY_SCAN - 2, W - 16, C_GRID);
      tft.drawFastHLine(8, TY_HINT - 2, W - 16, C_GRID);
    }
  }

  const bool fB = (toolSub == 0), eB = fB && editandoParam;
  int32_t kb = brilloPct * 16 + (fB ? 8 : 0) + (eB ? 4 : 0);
  if (kb != kToolBrk) {
    kToolBrk = kb;
    char v[12];
    snprintf(v, sizeof v, "%3d%%", brilloPct);
    filaGauge(TY_BRK, "BL ", (brilloPct - BRK_MIN) / (float)(BRK_MAX - BRK_MIN), 0.75f,
              C_YEL, fB, eB, v, true);
  }

  const bool fR = (toolSub == 1), eR = fR && editandoParam;
  const char *rt = ROT_TXT[eR ? rotSel : rotIdx];
  int32_t kr = hashTxt(rt, (fR ? 1 : 0) | (eR ? 2 : 0));
  if (kr != kToolRot) { kToolRot = kr; filaToolsScan(TY_ROT, "ROT ", rt, fR, eR, eR ? C_CYAN : C_TXT); }

  const bool fW = (toolSub == 2), eW = fW && editandoParam;
  const char *vt = VIEW_TXT[scrubView];
  int32_t kw = hashTxt(vt, (fW ? 1 : 0) | (eW ? 2 : 0));
  if (kw != kToolView) { kToolView = kw; filaToolsScan(TY_VIEW, "VIEW", vt, fW, eW, scrubView ? C_MAG : C_TXT); }

  const bool fS = (toolSub == 3), eS = fS && editandoParam;
  int32_t ks = hashTxt(skinNombre, (fS ? 1 : 0) | (eS ? 2 : 0));
  if (ks != kToolSkin) { kToolSkin = ks; filaToolsScan(TY_SKIN, "SKIN", skinNombre, fS, eS, skinPreset > 0 || strcmp(skinNombre, "CYBER") ? C_MAG : C_TXT); }

  int32_t kbat = batPct * 4 + (colorBateria() & 3);
  kbat ^= ((int32_t)(vBat * 100.0f)) << 8;
  if (kbat != kToolBat) {
    kToolBat = kbat;
    filaToolsBateria();
  }

  if (TY_VOLT > 0) {
    int32_t kv = (int32_t)(vBat * 100.0f);
    if (kv != kToolVolt) {
      kToolVolt = kv;
      filaToolsVoltaje();
    }
  }

  const bool f1 = (toolSub == 4), e1 = f1 && editandoParam;
  const bool f2 = (toolSub == 5), e2 = f2 && editandoParam;
  const int trk = snapUI.trackActual;
  char t1[24], t2[24];
  uint16_t c1 = C_TXT;
  if (!snapUI.tieneWav) {
    snprintf(t1, sizeof t1, "N/A (MP3)");
    c1 = C_DIM;
  } else if (snapUI.analizando) {
    snprintf(t1, sizeof t1, "ANALYZING %d%%", snapUI.anPct);
    c1 = C_YEL;
  } else {
    int d = (trk >= 0 && trk < MAX_TRACKS) ? bpmDet10[trk] : 0;
    if (d > 0)      { snprintf(t1, sizeof t1, "THIS TRK %d.%d", d / 10, d % 10); c1 = C_GRN; }
    else if (d < 0) { snprintf(t1, sizeof t1, "THIS TRK: FAIL"); c1 = C_RED; }
    else            { snprintf(t1, sizeof t1, "THIS TRK  --"); }
  }
  if (snapUI.analizando)        snprintf(t2, sizeof t2, "%d LEFT", snapUI.anRestan);
  else if (snapUI.anRestan > 0) snprintf(t2, sizeof t2, "%d PENDING", snapUI.anRestan);
  else                          snprintf(t2, sizeof t2, "ALL DONE");

  int32_t k1 = hashTxt(t1, (f1 ? 1 : 0) | (e1 ? 2 : 0));
  if (k1 != kToolScan) { kToolScan = k1; filaToolsScan(TY_SCAN, "SCAN", t1, f1, e1, c1); }
  int32_t k2 = hashTxt(t2, (f2 ? 1 : 0) | (e2 ? 2 : 0));
  if (k2 != kToolSall) {
    kToolSall = k2;
    filaToolsScan(TY_SALL, "ALL ", t2, f2, e2, snapUI.anRestan > 0 ? C_TXT : C_GRN);
  }

  if (TY_HINT > 0) {
    int32_t kh = (editandoParam ? 8 : 0) + toolSub;
    if (kh != kToolHint) { kToolHint = kh; filaToolsHint(); }
  }
}

// Aplica rotIdx: recalcula el layout, recrea los canvas al nuevo ancho y repinta todo
void aplicarRotacion() {
  aplicarLayout();
  tft.setRotation(rotIdx);
  fila.~GFXcanvas16();  new (&fila)  GFXcanvas16(W, ROW_H);
  filaW.~GFXcanvas16(); new (&filaW) GFXcanvas16(W, WAVE_H_MAX);
  topC.~GFXcanvas16();  new (&topC)  GFXcanvas16(W, TOP_H);
  dockC.~GFXcanvas16(); new (&dockC) GFXcanvas16(W, BOT_H);
  tft.fillScreen(C_BG);
  rotSel = rotIdx;
  if (topLen > TOP_CHARS) { topLen = TOP_CHARS; topMsg[topLen] = 0; }
  if (topTyped > topLen) topTyped = topLen;
  kEstado = kBarra = kTiempo = kRate = kVol = kInfo = kLoop = -1;
  invalidarTools();
  ajustarTop();
  offAnterior = -1;
  topSucio = true;
  needDock = true;
  needLista = true;
  needFull = true;
}

// ---------- Editor de skin ----------
bool skinEd = false, skinSucio = false;
int skinF = 0;      // campo: 0 PRESET, 1 COLOR, 2 R, 3 G, 4 B, 5 FILE
int skinSel = 3;    // color que se está editando (índice en SKIN_PTR)
int skinAct = 0;    // acción del campo FILE: 0 = SAVE, 1 = LOAD

void filaSkinColor(int y, bool foco) {
  fila.fillScreen(C_BG);
  fila.setTextSize(1);
  fila.setTextWrap(false);
  if (foco) fila.fillRect(2, 0, 28, 10, C_CYAN);
  fila.setTextColor(foco ? C_BG : C_DIM);
  fila.setCursor(4, 1);
  fila.print("CLR");
  fila.setTextColor(C_TXT);
  fila.setCursor(34, 1);
  fila.print(SKIN_KEY[skinSel]);
  fila.drawRect(W - 41, 0, 36, 10, C_TXT);
  fila.fillRect(W - 40, 1, 34, 8, *SKIN_PTR[skinSel]);
  empujar(fila, y);
}

void filaSkinPaleta(int y) {
  fila.fillScreen(C_BG);
  for (int i = 0; i < SKIN_N; i++) {
    const int x = 5 + i * 10;
    fila.drawRect(x - 1, 0, 10, 10, i == skinSel ? C_YEL : C_DIM);
    fila.fillRect(x, 1, 8, 8, *SKIN_PTR[i]);
  }
  empujar(fila, y);
}

void pintarSkin() {
  if (!skinSucio) return;
  skinSucio = false;
  int r = 0;
  if (!paisaje()) {
    fila.fillScreen(C_BG);
    fila.setTextSize(1);
    fila.setTextWrap(false);
    fila.setTextColor(C_MAG);
    fila.setCursor(4, 1);
    fila.print("SKIN.EDIT");
    fila.setTextColor(C_DIM);
    fila.setCursor(W - 4 - 9 * 6, 1);
    fila.print("HOLD=EXIT");
    empujar(fila, LIST_Y);
    r = 1;
  }
  filaToolsScan(LIST_Y + 11 * r++, "PRST", skinNombre, skinF == 0, skinF == 0, C_TXT);
  filaSkinColor(LIST_Y + 11 * r++, skinF == 1);
  static const char *const CH[3] = {"R ", "G ", "B "};
  static const uint16_t CHC[3] = {0xF9A6, 0x37E6, 0x5BFF};
  for (int c = 0; c < 3; c++) {
    char v[8];
    snprintf(v, sizeof v, "%3d", skinRGB[skinSel][c]);
    filaGauge(LIST_Y + 11 * r++, CH[c], skinRGB[skinSel][c] / 255.0f, 0.0f, CHC[c], skinF == 2 + c, skinF == 2 + c, v, true);
  }
  filaToolsScan(LIST_Y + 11 * r++, "FILE", skinAct ? "LOAD skin.txt" : "SAVE skin.txt", skinF == 5, skinF == 5, C_TXT);
  filaSkinPaleta(LIST_Y + 11 * r++);
}

void skinSalir() {
  skinEd = false;
  needFull = true;
  needDock = true;
  topSucio = true;
  invalidarTools();
  toast("SKIN OK", true);
}

void skinControles(const Entrada::Eventos &ev) {
  if (ev.swLongPress) { skinSalir(); return; }
  if (ev.sigClic) {                                   // SIG = siguiente campo
    skinF = (skinF + 1) % 6;
    skinSucio = true;
    static const char *const SF[6] = {"SKIN: PRESET", "SKIN: PICK COLOR", "SKIN: RED", "SKIN: GREEN", "SKIN: BLUE", "SKIN: SAVE/LOAD"};
    toast(SF[skinF], true);
  }
  if (ev.pasosGiro != 0) {
    skinSucio = true;
    if (skinF == 0) {
      skinCargarPreset(skinPreset + (ev.pasosGiro > 0 ? 1 : -1));
      topSucio = needDock = true;
    } else if (skinF == 1) {
      skinSel = ((skinSel + ev.pasosGiro) % SKIN_N + SKIN_N) % SKIN_N;
    } else if (skinF <= 4) {
      uint8_t &v = skinRGB[skinSel][skinF - 2];
      v = (uint8_t)constrain((int)v + ev.pasosRapidos * 8, 0, 255);
      strcpy(skinNombre, "CUSTOM");
      skinAplicar();
      topSucio = needDock = true;
    } else {
      skinAct ^= 1;
    }
  }
  if (ev.swClic) {
    if (skinF == 5) {
      skinRes = 0;
      cmdSkin = skinAct ? 2 : 1;
      toast(skinAct ? "LOADING SKIN..." : "SAVING SKIN...", true);
    } else {
      skinF = 5;                                      // clic en cualquier campo: salta a SAVE/LOAD
      skinSucio = true;
    }
  }
}

void cambiarVista(Vista nueva) {
  if (vista == nueva) return;
  vista = nueva;
  tScroll = millis();
  offAnterior = -1;
  needFull = true;
}

void renderizar() {
  if (skinEd) {
    if (needFull) {
      needFull = false;
      needDock = true;
      tft.fillRect(0, TOP_H, W, BOT_Y - TOP_H, C_BG);
      skinSucio = true;
    }
    pintarSkin();
    if (needDock) { needDock = false; dibujarDock(); }
    return;
  }
  if (needFull) {
    needFull = false;
    needLista = false;
    needFilaA = needFilaB = -1;
    needDock = true;
    tft.fillRect(0, TOP_H, W, BOT_Y - TOP_H, C_BG);
    if (vista == LISTA) {
      dibujarLista();
    } else if (vista == PROGRESO) {
      pintarTitulo(0);
      pintarArtista(0);
      pintarProgreso(true);
    } else {
      pintarTools(true);
    }
  } else if (vista == LISTA) {
    if (needLista) {
      needLista = false;
      needFilaA = needFilaB = -1;
      dibujarLista();
    } else {
      if (needFilaA >= 0) { repintarIdx(needFilaA); needFilaA = -1; }
      if (needFilaB >= 0) { repintarIdx(needFilaB); needFilaB = -1; }
    }
  } else if (vista == PROGRESO) {
    pintarProgreso(false);
  } else {
    pintarTools(false);
  }
  if (needDock) {
    needDock = false;
    dibujarDock();
  }
}

void actualizarTitulo() {
  if (trackCount == 0 || needFull || vista == TOOLS) return;
  static unsigned long ultimo = 0;
  if (millis() - ultimo < MS_POR_PIXEL) return;
  ultimo = millis();
  const long t = (long)(millis() - tScroll) - (long)PAUSA_INICIO;

  String n;
  int chars;
  if (vista == LISTA) {
    int e = (cursor >= 0 && cursor < entradasN) ? entradas[cursor] : ENT_BACK;
    n = textoEntrada(e);
    chars = (W - GUT - (e >= ENT_ALBUM ? 10 : 0)) / 6;
  } else {
    n = titulo(snapUI.trackActual);
    chars = (W - 4) / 6;
  }
  if ((int)n.length() > chars) {
    int periodo = n.length() * 6 + GAP;
    int off = (t > 0) ? (t / MS_POR_PIXEL) % periodo : 0;
    if (off != offAnterior) {
      offAnterior = off;
      if (vista == LISTA) dibujarFila(cursor - topIdx, cursor, off);
      else pintarTitulo(off);
    }
  }

  if (vista == PROGRESO && !ondaGrande()) {
    String a = artistaAlbum(snapUI.trackActual);
    if ((int)a.length() > chars) {
      static int offArtAnt = -1;
      int periodo = a.length() * 6 + GAP;
      int off = (t > 0) ? (t / MS_POR_PIXEL) % periodo : 0;
      if (off != offArtAnt) {
        offArtAnt = off;
        pintarArtista(off);
      }
    }
  }
}

void detectarCambiosAudio() {
  static bool rev0 = false, pau0 = false;
  if (snapUI.enReversa != rev0) {
    rev0 = snapUI.enReversa;
    needDock = true;
    toast(rev0 ? "<< REVERSE" : "PLAY >", true);
  }
  if (snapUI.pausado != pau0) {
    pau0 = snapUI.pausado;
    needDock = true;
    topSucio = true;
  }
  static bool an0 = false;
  if (an0 && !snapUI.analizando) {
    toast("SCAN DONE", true);
    kInfo = kToolScan = kToolSall = -1;
  }
  an0 = snapUI.analizando;
  static bool lp0 = false;
  if (snapUI.loopActivo != lp0) {
    lp0 = snapUI.loopActivo;
    needDock = true;
    kLoop = kBarra = -1;
  }
}

void guardarBpm(int t) {
  if (t < 0 || t >= MAX_TRACKS || !bpmManual[t]) return;
  bpmManual[t] = false;
  cmdBpmVal = (int)(bpmBase[t] * 10.0f + 0.5f);
  cmdBpmIdx = t;
  toast("BPM SAVED", true);
}

void iniciarScan(bool todas) {
  if (snapUI.analizando) { toast("BUSY: ANALYZANDO", true); return; }
  if (todas) {
    if (snapUI.anRestan <= 0) { toast("NADA PENDIENTE", true); return; }
    cmdAnalizar = -2;
    toast("SCANNEO", true);
  } else {
    if (!snapUI.tieneWav) { toast("SCAN LOCKED (MP3)", true); return; }
    cmdAnalizar = snapUI.trackActual;
    toast("ANALYZING TRACK", true);
  }
}

void toastCue() {
  int trk = snapUI.trackActual;
  bool tiene = (trk >= 0 && trk < MAX_TRACKS && cueFrames[trk][cueSlot] >= 0);
  toastf(true, "CUE %d (%s)", cueSlot + 1, tiene ? "READY" : "EMPTY");
}

void enviarLoop(bool on) {
  cmdLoopBpm10 = (int)(bpmBaseActual() * 10.0f + 0.5f);
  cmdLoopDiv = loopDiv;
  cmdLoop = on ? 1 : 0;
}

void toastRate() {
  toastf(true, "RATE %d.%02dx %dBPM", velCent / 100, velCent % 100, (bpmEfectivo10() + 5) / 10);
}

void toastMenu() {
  switch (menuIdx) {
    case MENU_PLAYPAUSE: toastf(true, "%s", snapUI.pausado ? "PLAY >" : "PAUSA ||"); break;
    case MENU_CUE:       toastCue(); break;
    case MENU_RATE:
      if (snapUI.tieneWav) toastRate();
      else                 toast("RATE LOCKED (MP3)", true);
      break;
    case MENU_VOL:       toastf(true, "VOL %d%%", volCent); break;
    case MENU_REV:
      if (!snapUI.tieneWav) toast("REVERSE LOCKED (MP3)", true);
      else                  toast(revFijo ? "REV LOCK  2xCLK=OFF" : "HOLD=REV 2xCLK=LOCK", true);
      break;
    case MENU_LOOP:
      if (snapUI.tieneWav) toastf(true, "LOOP %s %d.%d", LOOP_TXT[loopDiv], bpmEfectivo10() / 10, bpmEfectivo10() % 10);
      else                 toast("LOOP LOCKED (MP3)", true);
      break;
    case MENU_TOOLS:
      toastf(true, "BL %d%%  BAT %d%%", brilloPct, batPct);
      break;
  }
}

// ---- Scratch (vinilo) ----
// Volante de inercia: cada clic del encoder da un empujón al plato y la fricción lo va frenando.
// Así el encoder (que es a pulsos) se siente como un movimiento continuo y no como saltos.
constexpr int32_t SCR_Q = 65536;
constexpr float SCR_IMPULSO = 0.5f;            // empujón por clic (1 clic cada 40 ms = ~1.0x)
constexpr float SCR_TAU_MS = 80.0f;            // fricción: más alto = el plato tarda más en frenar
constexpr float SCR_VMAX = 6.0f;
float scrVel = 0.0f;
unsigned long scrTFis = 0;

bool scrFreno = false;                         // true = "mano sobre el plato" (clic del encoder)
inline float scrIdle() { return scrFreno ? 0.0f : 1.0f; }   // velocidad a la que vuelve el plato solo

void entrarVinyl() {
  scrubVinyl = true;
  scrFreno = false;
  scrVel = scrIdle();
  cmdScratchVelQ = (int32_t)(scrVel * (float)SCR_Q);
  cmdScrubVinylFrame = (int32_t)(scrubProg * (float)max((int32_t)1, snapUI.totalFrames));
  scrTFis = millis();
  needDock = true;
}

void salirVinyl() {
  scrubVinyl = false;
  cmdScratchVelQ = 0;
  cmdScratchSalir = true;
  needDock = true;
}

// ---- Estado base del encoder: giro = VOLUMEN ----
constexpr unsigned long MENU_IDLE_MS = 7000;   // sin tocar nada: cualquier menú/edición vuelve al estado base

void volverBase() {
  if (editandoParam && menuIdx == MENU_LOOP) guardarBpm(snapUI.trackActual);
  editandoParam = false;
  dockAbierto = false;
  menuIdx = MENU_VOL;
  rateSub = 0;
  if (vista == TOOLS) cambiarVista(PROGRESO);
  needDock = true;
  kLoop = kBarra = kTiempo = kRate = kVol = kInfo = -1;
  invalidarTools();
}

void abrirDock() {
  dockAbierto = true;
  dockSel = 0;
  menuIdx = DOCK_ITEMS[dockSel];
  needDock = true;
  kVol = -1;
  toastMenu();
}

// Botón LOOP (el que era REV): abre el menú LOOP con la edición de DIV activa
void abrirMenuLoop() {
  if (!snapUI.tieneWav) { toast("LOOP LOCKEADO (MP3)", true); return; }
  dockAbierto = false;
  menuIdx = MENU_LOOP;
  editandoParam = true;
  loopSub = 0;
  rateSub = 0;
  if (vista != PROGRESO) cambiarVista(PROGRESO);
  needDock = true;
  kLoop = kVol = kRate = -1;
  toast("LOOP: TURN=DIV", true);
}

// SIG + REV a la vez: abre el menú RATE con la edición activa (ya no está en el dock)
void abrirMenuRate() {
  if (!snapUI.tieneWav) { toast("RATE LOCKED (MP3)", true); return; }
  dockAbierto = false;
  menuIdx = MENU_RATE;
  editandoParam = true;
  rateSub = 0;
  if (vista != PROGRESO) cambiarVista(PROGRESO);
  needDock = true;
  kRate = kInfo = -1;
  toast("RATE: SIG=CRUSH", true);
}

void procesarControlesUI() {
  Entrada::Eventos ev = Entrada::poll(false);
  const unsigned long ahora = millis();

  // ---- REV mantenido con el encoder: al soltar vuelve a la normalidad (salvo que esté fijo) ----
  if (revHoldEnc) tEdit = tAct = ahora;              // mientras se mantiene: sin timeout de menú ni apagado de pantalla
  if (ev.swHoldFin && revHoldEnc) {
    revHoldEnc = false;
    if (!revFijo) {
      cmdReversa = 0;
      toast("REVERSE OFF", true);
    }
  }

  // ---- Actividad: despierta la pantalla (ese primer evento solo despierta, salvo el acorde) ----
  const bool actividad = ev.pasosGiro || ev.swClic || ev.swLongPress || ev.sigClic || ev.sigDobleClic ||
                         ev.sigLongPress || ev.revHoldInicio || ev.revHoldFin || ev.revClic || ev.revDobleClic ||
                         ev.chordSigRev;
  if (actividad) {
    tAct = ahora;
    tEdit = ahora;                                   // cualquier toque reinicia el reloj de inactividad del menú
    if (pantallaOff) {
      pantallaEncender();
      if (!ev.chordSigRev) return;
    }
  }

  // ---- SIG + REV a la vez: abre el menú RATE (si ya está abierto, lo cierra) ----
  if (ev.chordSigRev) {
    if (scrubbing) {
      toast("SCRUB: SIG=BYE!", true);
    } else if (menuIdx == MENU_RATE && editandoParam) {
      toast("PITCHEO", true);
      volverBase();
    } else {
      abrirMenuRate();
    }
    return;
  }

  // ---- Editor de skin: se queda con todos los controles ----
  if (skinEd) { skinControles(ev); return; }

  if (revFijo && !snapUI.enReversa && ahora - tRevFijo > 500) revFijo = false;

  // ---- Botón LOOP (antes REV) ----
  //  clic  : zoom de la waveform si se está colocando un CUE con vista WAVE; si no, abre el menú LOOP
  //  doble : siguiente función del menú LOOP (DIV > BPM > WIN > WIDTH > SCAN > GRAINS)
  //  La reversa ahora está en el dock (mantener el encoder > REV).
  if (ev.revClic) {
    if (zoomCtx()) {
      wzoom = wzoom % 5 + 1;
      kBarra = -1;
      toastf(true, "ZOOM x%d", wzoom);
    } else if (!scrubbing && !(menuIdx == MENU_LOOP && editandoParam)) {
      abrirMenuLoop();
    }
  }
  if (ev.revDobleClic && !scrubbing && menuIdx == MENU_LOOP && editandoParam) {
    loopSub = (loopSub + 1) % 6;
    kLoop = -1;
    static const char *const LS2[6] = {"LOOP: TURN=DIV", "LOOP: TURN=BPM", "LOOP: TURN=WIN", "LOOP: WIN WIDTH", "LOOP: SCAN < OFF >", "LOOP: GRAINS 1/2"};
    toast(LS2[loopSub], true);
  }

  // ---- Doble clic en SIG mientras se hace scrub: alterna modo VINYL ----
  if (ev.sigDobleClic && scrubbing && snapUI.tieneWav) {
    if (scrubVinyl) { salirVinyl(); scrubProg = snapUI.progreso; }
    else            { entrarVinyl(); }
    topSucio = true;
    toast(scrubVinyl ? "VINYL SCRUB ON" : "SCRUB TRAD", true);
  }

  // ---- Botón SIG ----
  if (ev.sigClic) {
if (scrubbing) {
      scrubbing = false;
      if (scrubVinyl) salirVinyl();                       // el audio sigue justo donde quedó el plato
      else            cmdSeekFrame = constrain((int32_t)(scrubProg * (float)snapUI.totalFrames), (int32_t)0, max((int32_t)0, snapUI.totalFrames - 1));
      scrubVinyl = false;
      needDock = true;
      topSucio = true;
      toast("SEEK OK", true);
    }else if (vista == LISTA) {
      cambiarVista(PROGRESO);
      needDock = true;
      toast("VIEW: NOW PLAYING", true);
    } else if (editandoParam && menuIdx == MENU_CUE) {
      cueSlot = (cueSlot + 1) % MAX_CUES;
      tEdit = ahora;
      kBarra = kTiempo = -1;
      toastCue();
    } else if (editandoParam && menuIdx == MENU_RATE && snapUI.tieneWav) {
      rateSub = (rateSub + 1) % 3;
      tEdit = ahora;
      kRate = kInfo = -1;
      toast(rateSub == 0 ? "RATE: TURN=RATE" : (rateSub == 1 ? "CRUSH: TURN=BITS" : "CRUSH: TURN=SR/N"), true);
    } else if (editandoParam && menuIdx == MENU_LOOP) {
      loopSub = (loopSub + 1) % 6;
      kLoop = -1;
      static const char *const LS[6] = {"LOOP: TURN=DIV", "LOOP: TURN=BPM", "LOOP: TURN=WIN", "LOOP: WIN WIDTH", "LOOP: SCAN < OFF >", "LOOP: GRAINS 1/2"};
      toast(LS[loopSub], true);
    } else if (editandoParam && menuIdx == MENU_TOOLS) {
      toolSub = (toolSub + 1) % TOOL_COUNT;
      tEdit = ahora;
      invalidarTools();
      rotSel = rotIdx;
      static const char *const TS[6] = {"TOOLS: BRIGHT", "TOOLS: ROTATE", "TOOLS: SCRUB VIEW", "TOOLS: SKIN", "TOOLS: SCAN TRK", "TOOLS: SCAN ALL"};
      toast(TS[toolSub], true);
    } else {
      editandoParam = false;
      dockAbierto = false;
      menuIdx = MENU_VOL;
      abrirLista();
      cambiarVista(LISTA);
      needDock = true;
      toast("7u7 SETLIST 7u7", true);
    }
  }

  // ---- SIG largo: cicla SCRUB NORMAL <-> SCRUB VINYL ----
  if (ev.sigLongPress && snapUI.tieneWav) {
    if (!scrubbing) {
      scrubbing = true;
      scrubVinyl = false;
      editandoParam = false;
      scrubProg = snapUI.progreso;
      if (vista != PROGRESO) cambiarVista(PROGRESO);
      if (scrubView == 1 && ondaTrack != snapUI.trackActual) cmdOnda = true;
      kBarra = -1;
      needDock = true;
      topSucio = true;
      toast("SCRUB NORMAL", true);
    } else if (!scrubVinyl) {
      entrarVinyl();
      topSucio = true;
      toast("SCRUB VINYL", true);
    } else {
      salirVinyl();
      scrubProg = snapUI.progreso;
      topSucio = true;
      toast("SCRUB NORMAL", true);
    }
  }

  // ---- Scrub: giro = mover, clic = guardar cue, largo = borrar cue ----
  if (scrubbing && snapUI.tieneWav) {
    if (scrubVinyl && snapUI.totalFrames > 0) {
      const unsigned long dtm = ahora - scrTFis;
      scrTFis = ahora;
      if (ev.pasosGiro != 0) {
        const float imp = ev.pasosGiro * SCR_IMPULSO;
        if (imp * scrVel < 0.0f) scrVel = imp * 1.5f;   // jalar al revés: invierte el disco casi de inmediato
        else                                  scrVel += imp;
      }
      const float tau = scrFreno ? 35.0f : SCR_TAU_MS;                         // con la mano se frena más rápido
      scrVel = scrIdle() + (scrVel - scrIdle()) / (1.0f + (float)dtm / tau);   // fricción / motor
      if (fabsf(scrVel - scrIdle()) < 0.02f) scrVel = scrIdle();
      scrVel = constrain(scrVel, -SCR_VMAX, SCR_VMAX);
      cmdScratchVelQ = (int32_t)(scrVel * (float)SCR_Q);
      if (ev.pasosGiro != 0) {
        const float av = fabsf(scrVel);
        toastf(true, "VNL %s%d.%dx", scrVel < 0 ? "-" : "", (int)av, ((int)(av * 10.0f)) % 10);
      }
      scrubProg = constrain(snapUI.progreso, 0.0f, 0.995f);   // la posición real la manda Core 0
    } else if (ev.pasosGiro != 0) {
      if (zoomActivo()) {
        // con zoom: ~2 px de la waveform por clic, para dejar el cue en el punto exacto
        const float fr = ev.pasosRapidos * ((float)zoomSpanDeseado() / (float)BAR_W) * 2.0f;
        scrubProg = constrain(scrubProg + fr / (float)max((int32_t)1, snapUI.totalFrames), 0.0f, 0.995f);
        const float base = snapUI.rateActual * 100.0f / (float)max(1, velCent);
        const int32_t cs = (int32_t)(scrubProg * (float)snapUI.totalFrames * 100.0f / base);
        toastf(true, "SCRUB %02d:%02d.%02d", (int)(cs / 6000), (int)((cs / 100) % 60), (int)(cs % 100));
      } else {
        scrubProg = constrain(scrubProg + ev.pasosRapidos * 0.01f, 0.0f, 0.995f);
        uint32_t s = (uint32_t)(scrubProg * snapUI.segTotal);
        toastf(true, "SCRUB %02u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
      }
    }
    int trk = snapUI.trackActual;
    if (ev.swClic && scrubVinyl) {
      scrFreno = !scrFreno;
      toast(scrFreno ? "PLATO: STOP" : "PLATO: PLAY", true);
    } else if (ev.swClic && snapUI.totalFrames > 0 && trk >= 0 && trk < MAX_TRACKS) {
      cueFrames[trk][cueSlot] = (int32_t)(scrubProg * snapUI.totalFrames);
      kBarra = -1; kTiempo = -1;
      toastf(true, "CUE %d SAVED", cueSlot + 1);
    }
    if (ev.swLongPress && scrubVinyl && snapUI.totalFrames > 0 && trk >= 0 && trk < MAX_TRACKS) {
      cueFrames[trk][cueSlot] = snapUI.frameActual;        // en vinyl el clic largo GUARDA el cue
      kBarra = -1; kTiempo = -1;
      toastf(true, "CUE %d SAVED", cueSlot + 1);
    } else if (ev.swLongPress && trk >= 0 && trk < MAX_TRACKS) {
      cueFrames[trk][cueSlot] = -1;
      kBarra = -1; kTiempo = -1;
      toastf(true, "CUE %d LIMPIO", cueSlot + 1);
    }
    return;
  }

  // ---- Vista SETLIST: giro = elegir canción, clic = cargarla ----
  if (vista == LISTA) {
    if (ev.pasosGiro != 0) moverCursor(cursor + ev.pasosRapidos);
    if (ev.swLongPress && listaAlbum >= 0) subirNivel();
    if (ev.swClic && entradasN > 0) {
      const int e = entradas[cursor];
      if (e == ENT_BACK) {
        subirNivel();
      } else if (e >= ENT_ALBUM) {
        entrarAlbum(e - ENT_ALBUM);
      } else if (snapUI.analizando) {
        toast("!!!: ANALYZANDO", true);
      } else {
        cmdReproducirIdx = e;
        cambiarVista(PROGRESO);
        needDock = true;
        toastf(false, "LOAD TRACK %02d", e + 1);
      }
    }
    return;
  }

  // ---- Encoder mantenido: abre el dock; dentro de un menú/edición, regresa al estado base (volumen) ----
  if (ev.swLongPress) {
    if (dockAbierto && menuIdx == MENU_REV && !editandoParam) {
      // En REV: mantener el encoder = reversa mientras esté presionado (al soltar, swHoldFin la apaga)
      if (!snapUI.tieneWav) {
        toast("REVERSE LOCKED (MP3)", true);
      } else {
        revHoldEnc = true;
        cmdReversa = 1;
        toast("REVERSE  <<", true);
      }
    } else if (editandoParam || dockAbierto) {
      toast("OK", true);
      volverBase();
    } else {
      abrirDock();
    }
  }

  // ---- Giro del Encoder ----
  if (ev.pasosGiro != 0) {
    tEdit = ahora;
    if (!editandoParam && !dockAbierto) {
      volCent = constrain(volCent + ev.pasosRapidos * VOL_PASO, 0, VOL_MAX);   // estado base: VOLUMEN
      cmdVolCent = volCent;
      toastf(true, "VOL %d%%", volCent);
    } else if (!editandoParam) {
      dockSel = ((dockSel + ev.pasosGiro) % DOCK_N + DOCK_N) % DOCK_N;
      menuIdx = DOCK_ITEMS[dockSel];
      if (vista == TOOLS && menuIdx != MENU_TOOLS) {
        cambiarVista(PROGRESO);
      }
      needDock = true;
      toastMenu();
    } else if (menuIdx == MENU_CUE && snapUI.tieneWav) {
      cueSlot = ((cueSlot + ev.pasosGiro) % MAX_CUES + MAX_CUES) % MAX_CUES;
      kBarra = kTiempo = -1;
      toastCue();
    } else if (menuIdx == MENU_RATE && snapUI.tieneWav) {
      if (rateSub == 0) {
        velCent = constrain(velCent + ev.pasosRapidos * VEL_PASO, VEL_MIN, VEL_MAX);
        cmdVelCent = velCent;
        toastRate();
      } else if (rateSub == 1) {
        fxBits = constrain(fxBits + ev.pasosGiro, 1, 16);
        cmdFx = true;
        toastf(true, "BITS %d%s", fxBits, fxBits == 16 ? " (OFF)" : "");
      } else {
        fxHold = constrain(fxHold + ev.pasosGiro, 1, 38);
        cmdFx = true;
        toastf(true, "SR/%d %s", fxHold, fxHold == 1 ? "(OFF)" : "HOLD");
      }
      kRate = kInfo = -1;
    } else if (menuIdx == MENU_VOL) {
      volCent = constrain(volCent + ev.pasosRapidos * VOL_PASO, 0, VOL_MAX);
      cmdVolCent = volCent;
      toastf(true, "VOL %d%%", volCent);
    } else if (menuIdx == MENU_LOOP && snapUI.tieneWav) {
      bool retrigger = false;
      if (loopSub == 0) {
        loopDiv = constrain(loopDiv + ev.pasosGiro, 0, LOOP_DIVS - 1);
        toastf(true, "LOOP %s", LOOP_TXT[loopDiv]);
        retrigger = true;
      } else if (loopSub == 1) {
        int t = snapUI.trackActual;
        if (t >= 0 && t < MAX_TRACKS) {
          int paso = (ev.pasosRapidos != ev.pasosGiro) ? ev.pasosRapidos * 10 : ev.pasosGiro;
          float ef = bpmBase[t] * velCent / 100.0f + paso / 10.0f;
          bpmBase[t] = constrain(ef * 100.0f / velCent, BPM_MIN / 10.0f, BPM_MAX / 10.0f);
          bpmManual[t] = true;
          toastf(true, "BPM %d.%d", bpmEfectivo10() / 10, bpmEfectivo10() % 10);
        }
        retrigger = true;
      } else if (loopSub == 2) {
        fxWinTipo = constrain(fxWinTipo + ev.pasosGiro, 0, 3);
        cmdFx = true;
        toastf(true, "WIN %s", WIN_NOM[fxWinTipo]);
      } else if (loopSub == 3) {
        fxWinAmt = constrain(fxWinAmt + ev.pasosGiro * 10, 10, 100);
        cmdFx = true;
        toastf(true, "WIN WIDTH %d%%", fxWinAmt);
      } else if (loopSub == 4) {
        fxScanIdx = constrain(fxScanIdx + ev.pasosGiro, -SCAN_N, SCAN_N);
        cmdFx = true;
        if (fxScanIdx == 0) toast("SCAN OFF", true);
        else toastf(true, "SCAN %s 1/%d", fxScanIdx > 0 ? "FWD" : "REV", SCAN_DEN[abs(fxScanIdx) - 1]);
      } else {
        fxGrains = constrain(fxGrains + ev.pasosGiro, 1, 2);
        cmdFx = true;
        toastf(true, "GRAINS %d", fxGrains);
      }
      kLoop = -1;
      if (retrigger && snapUI.loopActivo) enviarLoop(true);
    } else if (menuIdx == MENU_TOOLS) {
      if (toolSub == 0) {
        aplicarBrillo(brilloPct + ev.pasosRapidos * BRK_PASO);
        toastf(true, "BRIGHT %d%%", brilloPct);
      } else if (toolSub == 1) {
        rotSel = (rotSel + (ev.pasosGiro > 0 ? 1 : 3)) & 3;
        kToolRot = -1;
        toastf(true, "ROT %s", ROT_TXT[rotSel]);
      } else if (toolSub == 2) {
        scrubView = (ev.pasosGiro > 0) ? 1 : 0;
        kToolView = -1;
        if (scrubView == 1 && snapUI.tieneWav && ondaTrack != snapUI.trackActual) cmdOnda = true;
        toastf(true, "SCRUB VIEW %s", VIEW_TXT[scrubView]);
      } else if (toolSub == 3) {
        skinCargarPreset(skinPreset + (ev.pasosGiro > 0 ? 1 : -1));
        needFull = needDock = topSucio = true;
        toastf(true, "SKIN %s", skinNombre);
      } else {
        toast("CLK = START SCAN", true);
      }
    }
  }

  // ---- Clic del Encoder ----
  //  Estado base: clic = pausa/play, doble clic = siguiente canción (el 1er clic ya pausó/reanudó; al cambiar de canción
  //  la nueva empieza sonando). Dentro del dock o de una edición el clic actúa sobre el ítem activo.
  const bool base = !dockAbierto && !editandoParam && menuIdx == MENU_VOL;
  if (base && ev.swDobleClic) {
    ev.swClic = false;                               // este 2º clic no vuelve a alternar la pausa
    if (snapUI.analizando) {
      toast("AWANTA: ANALYZANDO", true);
    } else if (trackCount > 1) {
      const int n = (snapUI.trackActual + 1) % trackCount;
      cmdReproducirIdx = n;
      toastf(false, "NEXT TRACK %02d", n + 1);
    }
  }
  if (ev.swClic) {
    tEdit = ahora;
    if (base) {
      if (snapUI.analizando) { toast("AWANTA: ANALYZANDO", true); }
      else {
        cmdPausa = 2;
        toast(snapUI.pausado ? "PLAY >" : "PAUSA ||", true);
      }
    } else switch (menuIdx) {
      case MENU_REV:
        if (!snapUI.tieneWav) { toast("REVERSE LOCKED (MP3)", true); break; }
        // Clic simple: nada (para no activarlo por accidente). Doble clic: fija / suelta la reversa.
        if (ev.swDobleClic) {
          if (revFijo) {
            revFijo = false;
            if (!revHoldEnc) cmdReversa = 0;
            toast("REVERSE OFF", true);
          } else {
            revFijo = true;
            cmdReversa = 1;
            tRevFijo = ahora;
            toast("REVERSE LOCK", true);
          }
        }
        break;
      case MENU_CUE: {
        if (!snapUI.tieneWav) { toast("CUE LOCKED (MP3)", true); break; }
        int trk = snapUI.trackActual;
        if (!editandoParam) {
          editandoParam = true;
          if (vista != PROGRESO) cambiarVista(PROGRESO);
          needDock = true;
          toastf(true, "CUE MODE  C%d", cueSlot + 1);
        } else if (trk >= 0 && trk < MAX_TRACKS) {
          int32_t cf = cueFrames[trk][cueSlot];
          if (cf >= 0) {
            cmdSeekFrame = cf;
            toastf(true, "CUE %d  GO >>", cueSlot + 1);
          } else {
            cueFrames[trk][cueSlot] = snapUI.frameActual;
            kBarra = kTiempo = -1;
            toastf(true, "CUE %d SET", cueSlot + 1);
          }
        }
        break;
      }
      case MENU_RATE:
        // RATE ya no está en el dock (se abre con SIG+REV): el clic confirma y regresa al estado base
        toast("RATE SET", true);
        volverBase();
        break;
      case MENU_LOOP:
        if (!snapUI.tieneWav) { toast("LOOP LOCKEADO (MP3)", true); break; }
        if (!editandoParam) {
          editandoParam = true;
          loopSub = 0;
          if (vista != PROGRESO) cambiarVista(PROGRESO);
          needDock = true;
          kLoop = -1;
          toast("LOOP: TURN=DIV", true);
        } else {
          bool on = !snapUI.loopActivo;
          enviarLoop(on);
          toast(on ? "LOOP ON" : "LOOP OFF", true);
        }
        break;
      case MENU_TOOLS:
        if (vista != TOOLS) {
          cambiarVista(TOOLS);
          editandoParam = true;
          toolSub = 0;
          toast("TOOLS: SIG=NEXT", true);
        } else if (!editandoParam) {
          editandoParam = true;
          toast("TOOLS: SIG=NEXT", true);
        } else if (toolSub == 0) {
          editandoParam = false;
          toast("CONFIG SAVED 7u7", true);
        } else if (toolSub == 1) {
          editandoParam = false;
          if (rotSel != rotIdx) { rotIdx = rotSel; aplicarRotacion(); toast("ROTATED", true); }
          else toast("ROT SAME", true);
        } else if (toolSub == 2) {
          editandoParam = false;
          toast("VIEW SET", true);
        } else if (toolSub == 3) {
          skinEd = true;                                  // abre el editor de skin (HOLD = salir)
          skinF = 0;
          skinSucio = needFull = needDock = true;
          toast("SKIN EDITOR", true);
        } else {
          iniciarScan(toolSub == 5);
        }
        invalidarTools();
        needDock = true;
        break;
    }
  }

  // ---- Inactividad: cualquier menú, edición o dock regresa al estado base (el giro vuelve a ser VOLUMEN) ----
  if ((dockAbierto || editandoParam || menuIdx != MENU_VOL) && ahora - tEdit > MENU_IDLE_MS) {
    volverBase();
    toastf(true, "VOL %d%%", volCent);
  }
}

// =====================================================
//  Core 0: SD y reproducción de audio
// =====================================================
AudioFileSourceSD *src = nullptr;
AudioGenerator *gen = nullptr;
MiuProcessin *wavGen = nullptr;
AudioOutputI2S *out = nullptr;
int current = 0;
int fallos = 0;
bool mp3Pausado = false;

bool esAudio(String n) {
  n.toLowerCase();
  return n.endsWith(".wav") || n.endsWith(".mp3");
}

String leerLinea(File &f, int maxLen = 60) {
  String r;
  while (f.available()) {
    int c = f.read();
    if (c < 0 || c == '\n') break;
    if (c == '\r') continue;
    if ((int)r.length() < maxLen) r += (char)c;
  }
  return r;
}

void leerInfoAlbum(const String &carpeta, const String &txt, int a) {
  String ruta = "/" + carpeta + "/" + txt;
  File f = SD.open(ruta.c_str());
  if (!f) return;
  String l1 = limpiarTexto(leerLinea(f));
  String l2 = limpiarTexto(leerLinea(f));
  f.close();
  if (l1.length()) albumNombre[a] = l1;
  albumArtista[a] = l2;
}

void escanearSD() {
  trackCount = 0;
  albumCount = 0;
  String carpetas[MAX_ALBUMS];
  int nCarp = 0;

  File dir = SD.open("/");
  File e = dir.openNextFile();
  while (e) {
    String n = e.name();
    if (e.isDirectory()) {
      if (!n.startsWith(".") && !n.startsWith("$") && !n.startsWith("System") && nCarp < MAX_ALBUMS)
        carpetas[nCarp++] = n;
    } else if (trackCount < MAX_TRACKS && !n.startsWith(".") && esAudio(n)) {
      trackAlbum[trackCount] = -1;
      tracks[trackCount++] = n;
    }
    e.close();
    e = dir.openNextFile();
  }
  if (e) e.close();
  dir.close();

  for (int c = 0; c < nCarp && trackCount < MAX_TRACKS; c++) {
    String ruta = "/" + carpetas[c];
    File d = SD.open(ruta.c_str());
    if (!d) continue;
    const int a = albumCount;
    const int antes = trackCount;
    String txt = "";
    File f = d.openNextFile();
    while (f) {
      String n = f.name();
      if (!f.isDirectory() && !n.startsWith(".")) {
        String ln = n; ln.toLowerCase();
        if (esAudio(n)) {
          if (trackCount < MAX_TRACKS) {
            trackAlbum[trackCount] = a;
            tracks[trackCount++] = carpetas[c] + "/" + n;
          }
        } else if (txt.length() == 0 && ln.endsWith(".txt")) {
          txt = n;
        }
      }
      f.close();
      f = d.openNextFile();
    }
    if (f) f.close();
    d.close();

    if (trackCount > antes) {
      albumNombre[a] = limpiarTexto(carpetas[c]);
      albumArtista[a] = "";
      if (txt.length()) leerInfoAlbum(carpetas[c], txt, a);
      albumCount++;
    }
  }

  for (int i = 0; i < trackCount - 1; i++)
    for (int j = 0; j < trackCount - 1 - i; j++)
      if (strcasecmp(tracks[j].c_str(), tracks[j + 1].c_str()) > 0) {
        String t = tracks[j]; tracks[j] = tracks[j + 1]; tracks[j + 1] = t;
        int8_t ta = trackAlbum[j]; trackAlbum[j] = trackAlbum[j + 1]; trackAlbum[j + 1] = ta;
      }
}

void publicarEstado();

constexpr int AN_HOP = 512;
constexpr int AN_ENV = 2600;
constexpr int AN_LAGS = 700;
constexpr float AN_BPM_LO = 70.0f, AN_BPM_HI = 180.0f;
constexpr const char *BPM_ARCHIVO = "/bpm_cache.txt";

struct AnalisisBpm {
  bool activo = false;
  File f;
  int trk = -1;
  uint16_t canales = 2;
  uint32_t rate = 48000;
  int fase = 0;
  int paso = 0, pasos = 0;
  int lag = 0, lagMin = 0, lagMax = 0, lagTop = 0;
};
AnalisisBpm an;
uint16_t anEnv[AN_ENV];
int32_t anOn[AN_ENV];
float anR[AN_LAGS];
int16_t anBuf[AN_HOP * 2];
bool anLote = false;
bool anPausaForzada = false;
bool trackWav[MAX_TRACKS];

bool pistaEsWav(int i) {
  String l = tracks[i];
  l.toLowerCase();
  return l.endsWith(".wav");
}

void guardarBpmTxt() {
  SD.remove(BPM_ARCHIVO);
  File f = SD.open(BPM_ARCHIVO, FILE_WRITE);
  if (!f) return;
  for (int i = 0; i < trackCount && i < MAX_TRACKS; i++) {
    int v = bpmDet10[i];
    if (v > 0) {
      f.print(v / 10);
      f.print('.');
      f.print(v % 10);
      f.print('|');
      f.println(tracks[i]);
    }
  }
  f.close();
}

bool skinEscribirTxt() {
  SD.remove(SKIN_ARCHIVO);
  File f = SD.open(SKIN_ARCHIVO, FILE_WRITE);
  if (!f) return false;
  f.println("# Miu.OS skin: COLOR=RRGGBB (hex). Edita a mano o desde TOOLS > SKIN");
  f.print("NAME=");
  f.println(skinNombre);
  for (int i = 0; i < SKIN_N; i++) {
    char b[24];
    snprintf(b, sizeof b, "%s=%02X%02X%02X", SKIN_KEY[i], skinRGB[i][0], skinRGB[i][1], skinRGB[i][2]);
    f.println(b);
  }
  f.close();
  return true;
}

// Lee /skin.txt. Los colores que falten o estén mal escritos conservan su valor actual.
bool skinLeerTxt() {
  File f = SD.open(SKIN_ARCHIVO);
  if (!f) return false;
  uint8_t tmp[SKIN_N][3];
  memcpy(tmp, skinRGB, sizeof tmp);
  char nombre[12];
  strcpy(nombre, skinNombre);
  bool alguno = false;
  while (f.available()) {
    String l = leerLinea(f, 60);
    l.trim();
    if (l.length() == 0 || l[0] == '#') continue;
    int eq = l.indexOf('=');
    if (eq < 1) continue;
    String k = l.substring(0, eq);
    String v = l.substring(eq + 1);
    k.trim(); k.toUpperCase();
    v.trim();
    if (k == "NAME") {
      v.toUpperCase();
      strncpy(nombre, v.c_str(), sizeof nombre - 1);
      nombre[sizeof nombre - 1] = 0;
      continue;
    }
    if (v.length() < 6) continue;
    for (int i = 0; i < SKIN_N; i++) {
      if (k == SKIN_KEY[i]) {
        uint32_t x = strtoul(v.c_str(), nullptr, 16);
        tmp[i][0] = (x >> 16) & 255; tmp[i][1] = (x >> 8) & 255; tmp[i][2] = x & 255;
        alguno = true;
      }
    }
  }
  f.close();
  if (!alguno) return false;
  memcpy(skinRGB, tmp, sizeof skinRGB);
  strcpy(skinNombre, nombre);
  return true;
}

void bpmInicializar() {
  for (int i = 0; i < trackCount && i < MAX_TRACKS; i++) trackWav[i] = pistaEsWav(i);
  File f = SD.open(BPM_ARCHIVO);
  if (!f) return;
  while (f.available()) {
    String l = leerLinea(f, 200);
    int bar = l.indexOf('|');
    if (bar < 2) continue;
    float v = l.substring(0, bar).toFloat();
    String ruta = l.substring(bar + 1);
    ruta.trim();
    if (v < 20.0f || v > 300.0f) continue;
    for (int i = 0; i < trackCount && i < MAX_TRACKS; i++) {
      if (tracks[i] == ruta) { bpmDet10[i] = (int)(v * 10.0f + 0.5f); break; }
    }
  }
  f.close();
}

void bpmPausarAudio() {
  if (anPausaForzada) return;
  bool p = wavGen ? wavGen->estaPausado() : mp3Pausado;
  if (!p) {
    if (wavGen) wavGen->setPausa(true); else mp3Pausado = true;
    anPausaForzada = true;
  }
}

void bpmFin() {
  if (anPausaForzada) {
    if (wavGen) wavGen->setPausa(false); else mp3Pausado = false;
    anPausaForzada = false;
  }
  publicarEstado();
}

void bpmAbortar() {
  if (an.activo) { an.f.close(); an.activo = false; }
}

bool anCabecera(File &f, uint32_t &off, uint32_t &len, uint16_t &ch, uint32_t &rate) {
  uint8_t h[12];
  if (!f.seek(0) || f.read(h, 12) != 12) return false;
  if (memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "WAVE", 4) != 0) return false;
  uint32_t pos = 12;
  bool fmtOk = false;
  for (int k = 0; k < 24; k++) {
    uint8_t c[8];
    if (!f.seek(pos) || f.read(c, 8) != 8) return false;
    uint32_t sz = c[4] | (c[5] << 8) | (c[6] << 16) | ((uint32_t)c[7] << 24);
    if (memcmp(c, "fmt ", 4) == 0) {
      uint8_t b[16];
      if (sz < 16 || f.read(b, 16) != 16) return false;
      uint16_t fmt = b[0] | (b[1] << 8);
      ch = b[2] | (b[3] << 8);
      rate = b[4] | (b[5] << 8) | (b[6] << 16) | ((uint32_t)b[7] << 24);
      uint16_t bits = b[14] | (b[15] << 8);
      if ((fmt != 1 && fmt != 0xFFFE) || bits != 16 || ch < 1 || ch > 2) return false;
      fmtOk = true;
    } else if (memcmp(c, "data", 4) == 0) {
      if (!fmtOk) return false;
      off = pos + 8;
      uint32_t resto = (uint32_t)f.size() - off;
      len = (sz == 0 || sz > resto) ? resto : sz;
      return true;
    }
    pos += 8 + sz + (sz & 1);
  }
  return false;
}

bool bpmIniciarPista(int idx) {
  bpmAbortar();
  if (idx < 0 || idx >= trackCount || idx >= MAX_TRACKS) return false;
  an.trk = idx;
  if (!trackWav[idx]) { bpmDet10[idx] = -1; return false; }

  String ruta = "/" + tracks[idx];
  an.f = SD.open(ruta.c_str());
  if (!an.f) { bpmDet10[idx] = -1; return false; }

  uint32_t off = 0, len = 0, rate = 0;
  uint16_t ch = 2;
  if (!anCabecera(an.f, off, len, ch, rate)) { an.f.close(); bpmDet10[idx] = -1; return false; }

  const uint32_t total = len / (2u * ch);
  int pasos = (int)((rate * 28UL) / AN_HOP);
  if (pasos > AN_ENV) pasos = AN_ENV;
  const int disponibles = (int)(total / AN_HOP) - 4;
  if (disponibles < 600) { an.f.close(); bpmDet10[idx] = -1; return false; }
  if (pasos > disponibles) pasos = disponibles;
  uint32_t frameIni = total / 4;
  if (frameIni + (uint32_t)pasos * AN_HOP > total) frameIni = total - (uint32_t)pasos * AN_HOP;

  if (!an.f.seek(off + frameIni * 2u * ch)) { an.f.close(); bpmDet10[idx] = -1; return false; }
  an.canales = ch;
  an.rate = rate;
  an.paso = 0; an.pasos = pasos; an.fase = 0;
  an.activo = true;
  return true;
}

void bpmSiguiente() {
  an.activo = false;
  if (anLote) {
    for (int i = 0; i < trackCount && i < MAX_TRACKS; i++) {
      if (trackWav[i] && bpmDet10[i] == 0 && bpmIniciarPista(i)) return;
    }
    anLote = false;
  }
  bpmFin();
}

void bpmFallo() {
  if (an.trk >= 0 && an.trk < MAX_TRACKS) bpmDet10[an.trk] = -1;
  bpmAbortar();
  bpmSiguiente();
}

void bpmResolver() {
  auto sc = [&](int L) -> float {
    float v = anR[L];
    if (2 * L <= an.lagTop) v += 0.5f * anR[2 * L];
    return v;
  };
  float mejor = -1e30f;
  int Lm = -1;
  for (int L = an.lagMin; L <= an.lagMax; L++) {
    float v = sc(L);
    if (v > mejor) { mejor = v; Lm = L; }
  }
  if (Lm < 0 || mejor <= 0) { bpmFallo(); return; }

  float Lf = (float)Lm;
  if (Lm > an.lagMin && Lm < an.lagMax) {
    float a = sc(Lm - 1), b = sc(Lm), c = sc(Lm + 1);
    float den = a - 2.0f * b + c;
    if (den < -1e-6f) Lf += 0.5f * (a - c) / den;
  }
  float bpm = 60.0f / (Lf * (float)AN_HOP / (float)an.rate);
  while (bpm < AN_BPM_LO) bpm *= 2.0f;
  while (bpm > AN_BPM_HI) bpm *= 0.5f;
  bpmDet10[an.trk] = (int)(bpm * 10.0f + 0.5f);
  bpmAbortar();
  guardarBpmTxt();
  bpmSiguiente();
}

void bpmPasoUno() {
  if (an.fase == 0) {
    const uint32_t n = (uint32_t)AN_HOP * 2u * an.canales;
    if ((uint32_t)an.f.read((uint8_t *)anBuf, n) != n) { bpmFallo(); return; }
    uint32_t acc = 0;
    for (int i = 0; i < AN_HOP; i += 2) {
      int v = anBuf[i * an.canales];
      if (an.canales == 2) v = (v + anBuf[i * 2 + 1]) / 2;
      acc += (uint32_t)(v < 0 ? -v : v);
    }
    anEnv[an.paso++] = (uint16_t)(acc >> 8);

    if (an.paso >= an.pasos) {
      long suma = 0;
      anOn[0] = 0;
      for (int i = 1; i < an.pasos; i++) {
        int d = (int)anEnv[i] - (int)anEnv[i - 1];
        anOn[i] = d > 0 ? d : 0;
        suma += anOn[i];
      }
      int32_t media = suma / an.pasos;
      for (int i = 0; i < an.pasos; i++) anOn[i] -= media;

      const float hop = (float)AN_HOP / (float)an.rate;
      an.lagMin = max(2, (int)(60.0f / (AN_BPM_HI * hop)));
      an.lagMax = (int)(60.0f / (AN_BPM_LO * hop)) + 1;
      an.lagTop = min(an.lagMax * 2, min(AN_LAGS - 1, an.pasos / 3));
      if (an.lagTop < an.lagMax) { bpmFallo(); return; }
      an.lag = an.lagMin;
      an.fase = 1;
    }
    return;
  }

  const int N = an.pasos, L = an.lag;
  int64_t acc = 0;
  for (int i = 0; i + L < N; i++) acc += (int64_t)(anOn[i] >> 3) * (anOn[i + L] >> 3);
  anR[L] = (float)acc / (float)(N - L);
  if (++an.lag > an.lagTop) bpmResolver();
}

void bpmPaso() {
  if (!an.activo) return;
  for (int k = 0; k < 6 && an.activo; k++) bpmPasoUno();
}

void bpmSolicitar(int ca) {
  if (an.activo || anLote) return;
  if (ca == -2) {
    anLote = true;
  } else {
    if (ca < 0 || ca >= trackCount || ca >= MAX_TRACKS) return;
    bpmDet10[ca] = 0;
  }
  bpmPausarAudio();
  if (ca >= 0) { if (!bpmIniciarPista(ca)) bpmFin(); }
  else bpmSiguiente();
  publicarEstado();
}

void detener() {
  if (gen) { gen->stop(); delete gen; gen = nullptr; wavGen = nullptr; }
  if (src) { delete src; src = nullptr; }
  mp3Pausado = false;
}

void publicarEstado() {
  EstadoAudio s;
  s.listo = (trackCount > 0);
  s.trackActual = current;
  s.analizando = an.activo || anLote;
  if (an.activo) {
    s.anPct = (an.fase == 0)
      ? an.paso * 90 / max(1, an.pasos)
      : 90 + (an.lag - an.lagMin) * 10 / max(1, an.lagTop - an.lagMin + 1);
  }
  {
    int pend = 0;
    for (int i = 0; i < trackCount && i < MAX_TRACKS; i++) if (trackWav[i] && bpmDet10[i] == 0) pend++;
    s.anRestan = pend;
  }
  s.tieneWav = (wavGen != nullptr);
  s.enReversa = (wavGen && wavGen->enReversa());
  s.pausado = wavGen ? wavGen->estaPausado() : mp3Pausado;
  s.rateActual = wavGen ? wavGen->rateActual() : 48000;
  if (wavGen) {
    s.progreso = wavGen->progreso();
    s.seg = wavGen->seg();
    s.segTotal = wavGen->segTotal();
    s.frameActual = wavGen->posicionFrame();
    s.totalFrames = wavGen->framesTotales();
    s.loopActivo = wavGen->loopActivo();
    s.loopIni = wavGen->loopIni();
    s.loopFin = wavGen->loopFin();
  } else if (src && src->getSize()) {
    s.progreso = constrain((float)src->getPos() / src->getSize(), 0.0f, 1.0f);
  }

  mutex_enter_blocking(&estadoMtx);
  estadoAudio = s;
  mutex_exit(&estadoMtx);
}

void aplicarFx() {
  if (!wavGen) return;
  wavGen->setBits(fxBits);
  wavGen->setHold(fxHold);
  wavGen->setWin(fxWinTipo, fxWinAmt);
  wavGen->setScan(fxScanIdx, fxGrains);
}

void reproducir(int i) {
  if (trackCount == 0) return;
  detener();
  current = ((i % trackCount) + trackCount) % trackCount;

  String ruta = "/" + tracks[current];
  String l = tracks[current]; l.toLowerCase();

  src = new AudioFileSourceSD(ruta.c_str());
  if (l.endsWith(".mp3")) { gen = new AudioGeneratorMP3(); wavGen = nullptr; }
  else                    { wavGen = new MiuProcessin(); gen = wavGen; }
  if (wavGen) { wavGen->setVel(velCent / 100.0f); aplicarFx(); }

  if (gen->begin(src, out)) fallos = 0;
  else fallos++;

  publicarEstado();
}

void atenderComandosAudio() {
  if (an.activo || anLote) { cmdReproducirIdx = -1; cmdPausa = -1; }

  int playIdx = cmdReproducirIdx;
  if (playIdx >= 0) {
    cmdReproducirIdx = -1;
    reproducir(playIdx);
  }

  int8_t p = cmdPausa;
  if (p >= 0) {
    cmdPausa = -1;
    bool nuevoEstado = (p == 2) ? !(wavGen ? wavGen->estaPausado() : mp3Pausado) : (p == 1);
    if (wavGen) wavGen->setPausa(nuevoEstado);
    else mp3Pausado = nuevoEstado;
    publicarEstado();
  }

  int8_t rev = cmdReversa;
  if (rev >= 0) {
    cmdReversa = -1;
    if (wavGen) wavGen->setReversa(rev == 1);
    publicarEstado();
  }

  int vCent = cmdVelCent;
  if (vCent >= 0) {
    cmdVelCent = -1;
    if (wavGen) wavGen->setVel(vCent / 100.0f);
    publicarEstado();
  }

  int vol = cmdVolCent;
  if (vol >= 0) {
    cmdVolCent = -1;
    if (out) out->SetGain(vol / 100.0f);
  }

  int seekMil = cmdSeekMil;
  if (seekMil >= 0) {
    cmdSeekMil = -1;
    if (wavGen) wavGen->seekFraccion(seekMil / 1000.0f);
    else if (src && src->getSize()) src->seek((uint32_t)((seekMil / 1000.0f) * src->getSize()), SEEK_SET);
    publicarEstado();
  }

  int32_t seekF = cmdSeekFrame;
  if (seekF >= 0) {
    cmdSeekFrame = -1;
    if (wavGen) wavGen->seekFrame(seekF);
    publicarEstado();
  }

  int32_t vFrame = cmdScrubVinylFrame;
  if (vFrame >= 0) {
    cmdScrubVinylFrame = -1;
    if (wavGen) wavGen->scratchIniciar(vFrame);
    publicarEstado();
  }
  if (cmdScratchSalir) {
    cmdScratchSalir = false;
    if (wavGen) wavGen->scratchSalir();
    publicarEstado();
  }
  if (cmdOnda) {
    cmdOnda = false;
    if (wavGen) wavGen->calcularOnda(current);
    publicarEstado();
  }
  int32_t zc = cmdZoomCentro;
  if (zc >= 0) {
    cmdZoomCentro = -1;
    if (wavGen) wavGen->calcularZoom(zc, cmdZoomSpan, current);
    publicarEstado();
  }

  int8_t lp = cmdLoop;
  if (lp >= 0) {
    cmdLoop = -1;
    if (wavGen) {
      if (lp == 0) {
        wavGen->loopOff();
      } else {
        double bpm = cmdLoopBpm10 / 10.0;
        int d = constrain((int)cmdLoopDiv, 0, LOOP_DIVS - 1);
        double frames = wavGen->sampleRateBase() * (240.0 / bpm) / LOOP_DEN[d];
        wavGen->loopSet((int32_t)(frames + 0.5));
      }
    }
    publicarEstado();
  }

  if (cmdFx) {
    cmdFx = false;
    aplicarFx();
  }

  int ca = cmdAnalizar;
  if (ca != -1) {
    cmdAnalizar = -1;
    bpmSolicitar(ca);
  }

  int cs = cmdSkin;
  if (cs != 0) {
    cmdSkin = 0;
    if (cs == 1) {
      skinRes = skinEscribirTxt() ? 1 : -1;
    } else if (skinLeerTxt()) {
      skinPend = true;
      skinRes = 2;
    } else {
      skinRes = -2;
    }
  }

  int bi = cmdBpmIdx;
  if (bi >= 0) {
    cmdBpmIdx = -1;
    if (bi < trackCount && bi < MAX_TRACKS) {
      bpmDet10[bi] = cmdBpmVal;
      guardarBpmTxt();
    }
  }
}

void setup() {
  Serial.begin(115200);
    while (!Serial && millis() < 4000) delay(10);   // espera a que abras el monitor serie

    SPI1.setRX(SD_MISO);
    SPI1.setCS(SD_CS);
    SPI1.setSCK(SD_SCK);
    SPI1.setTX(SD_MOSI);

    Serial.printf("SD.begin a %u MHz...\n", (unsigned)SD_MHZ);
    if (!SD.begin(SD_CS, SD_SCK_MHZ(SD_MHZ), SPI1)) {
      Serial.println("SD.begin FALLO -> comunicacion/cableado/alimentacion/velocidad");
      publicarEstado(); return;
    }
    Serial.println("SD.begin OK");

    // Lista cruda de la raiz, para ver qué ve la Pico
    File r = SD.open("/");
    File f = r.openNextFile();
    while (f) {
      Serial.printf("  %s  %s  %u\n", f.name(), f.isDirectory() ? "DIR" : "FILE", (unsigned)f.size());
      f.close();
      f = r.openNextFile();
    }
    r.close();

    out = new AudioOutputI2S();
    out->SetPinout(I2S_BCLK, I2S_LRCK, I2S_DATA);
    out->SetGain(volCent / 100.0f);

    escanearSD();
    Serial.printf("escanearSD: %d pistas, %d albumes\n", trackCount, albumCount);
  if (trackCount == 0) { publicarEstado(); return; }
  bpmInicializar();
  if (skinLeerTxt()) skinPend = true;                 // Core 1 la aplica en cuanto arranca su loop
  reproducir((int)(rp2040.hwrand32() % (uint32_t)trackCount));   // siempre arranca con una canción al azar
}

void loop() {
  atenderComandosAudio();

  bool enPausa = wavGen ? wavGen->estaPausado() : mp3Pausado;
  if (gen && gen->isRunning()) {
    if (!enPausa && !gen->loop()) gen->stop();
  } else if (trackCount > 0 && fallos < trackCount) {
    reproducir(current + 1);
  }

  bpmPaso();

  static unsigned long tSnap = 0;
  if (millis() - tSnap >= 50) {
    tSnap = millis();
    publicarEstado();
  }

#if DEBUG_REV
  static unsigned long tDbg = 0;
  if (millis() - tDbg >= 1000) {
    tDbg = millis();
    if (wavGen) {
      Serial.printf("loop max=%luus  seek max=%luus  underruns=%lu\n",
                    (unsigned long)wavGen->maxLoopUs, (unsigned long)wavGen->maxSeekUs,
                    (unsigned long)wavGen->vacios);
      wavGen->resetStats();
    }
  }
#endif
}

// =====================================================
//  Core 1: arranque (pantalla de boot) y bucle de UI
// =====================================================
void bootLinea(int n, const char *txt, uint16_t col) {
  tft.setTextSize(1);
  tft.setTextWrap(false);
  tft.setTextColor(col, C_BG);
  tft.setCursor(4, 38 + n * 12);
  tft.print(txt);
}

void pantallaBoot() {
  tft.fillScreen(C_BG);
  tft.setTextSize(1);
  tft.setTextWrap(false);
  tft.setTextColor(C_MAG, C_BG);
  tft.setCursor(4, 6);
  tft.print("(^_^)/ Miu.OS");
  tft.setTextColor(C_DIM, C_BG);
  tft.setCursor(4, 18);
  tft.print("audio // bentium");
  tft.drawFastHLine(0, 30, W, C_MAG);
  bootLinea(0, "> Despertando", C_CYAN);

  const char *puntos[] = {"   ", ".  ", ".. ", "..."};
  unsigned long t0 = millis(), tp = 0;
  int k = 0;
  bool avisoNoSD = false;
  while (true) {
    snapUI = leerSnapshot();
    if (snapUI.listo && trackCount > 0) break;
    unsigned long ahora = millis();
    if (ahora - tp > 250) {
      tp = ahora;
      k = (k + 1) & 3;
      char b[24];
      snprintf(b, sizeof b, "> MOUNT SD%s", puntos[k]);
      bootLinea(1, b, C_CYAN);
    }
    if (!avisoNoSD && ahora - t0 > 6000) {
      avisoNoSD = true;
      bootLinea(3, ":( ! NO SD / NO TRACKS :( ", C_RED);
    }
    delay(10);
  }
  char b[24];
  bootLinea(1, ">  SD... OK  ", C_GRN);
  snprintf(b, sizeof b, "> %d HAY CANCIONE!", trackCount);
  bootLinea(2, b, C_GRN);
  bootLinea(3, "> ERES MUSICA, AMA TU VIDA <3 ", C_YEL);
  delay(2600);
}

// Pide a Core 0 la ventana de zoom cuando cambia el nivel, la pista o el cabezal sale de la ventana
void gestionarZoom() {
  static unsigned long tReq = 0;
  static int32_t seqAntes = 0;
  static bool esperando = false;
  if (esperando && (zoomSeq != seqAntes || millis() - tReq > 2500)) esperando = false;
  if (!zoomActivo() || esperando || snapUI.analizando || snapUI.totalFrames <= 0) return;

  const int32_t total = snapUI.totalFrames;
  const int32_t span = zoomSpanDeseado();
  const int32_t centro = scrubbing ? (int32_t)(scrubProg * (float)total) : snapUI.frameActual;
  const int32_t ini = zoomIni, sp = zoomSpan;

  bool pedir = (zoomTrack != snapUI.trackActual) || (sp != span);
  if (!pedir) {
    const int32_t m = sp / 10;
    if (centro < ini || centro >= ini + sp)                  pedir = true;
    else if (centro < ini + m && ini > 0)                    pedir = true;
    else if (centro >= ini + sp - m && ini + sp < total)     pedir = true;
  }
  if (pedir) {
    seqAntes = zoomSeq;
    esperando = true;
    tReq = millis();
    cmdZoomSpan = span;
    cmdZoomCentro = centro;      // se escribe al final: es el que dispara a Core 0
  }
}

void setup1() {
  initCues();
  Entrada::init();

  analogReadResolution(12);
  pinMode(BAT_ADC, INPUT);
  pinMode(TFT_BL, OUTPUT);
  analogWriteRange(4095);
  aplicarBrillo(brilloPct);
  actualizarBateria();

  SPI.setSCK(TFT_SCK);
  SPI.setTX(TFT_MOSI);
  SPI.setRX(4);
  tft.initR(INITR_BLACKTAB);
  tft.setSPISpeed(TFT_HZ);
  aplicarLayout();
  tft.setRotation(rotIdx);

  pantallaBoot();

  abrirLista();
  tft.fillScreen(C_BG);
  needFull = true;
  needDock = true;
  toast("WELCOME, OPERATOR", false);
  tAct = millis();
}

void loop1() {
  snapUI = leerSnapshot();

  if (skinPend) {                                   // Core 0 leyó /skin.txt: aplicar y repintar
    skinPend = false;
    skinAplicar();
    skinPreset = 0;
    needFull = needDock = topSucio = skinSucio = true;
    offAnterior = -1;
    invalidarTools();
    kEstado = kBarra = kTiempo = kRate = kVol = kInfo = kLoop = -1;
  }
  if (skinRes != 0) {
    const int r = skinRes;
    skinRes = 0;
    toast(r == 1 ? "SKIN SAVED" : r == 2 ? "SKIN LOADED" : r == -1 ? "SAVE FAILED" : "NO skin.txt", true);
  }
  if (!snapUI.listo || trackCount == 0) { delay(20); return; }

  actualizarBateria();

  static int trackPrev = -1;
  if (snapUI.trackActual != trackPrev) {
    if (trackPrev >= 0) guardarBpm(trackPrev);
    trackPrev = snapUI.trackActual;
    abrirLista();
    scrubbing = false;
    scrubVinyl = false;
    if (scrubView == 1 && snapUI.tieneWav) cmdOnda = true;   // waveform de la pista nueva
    if (!snapUI.tieneWav && editandoParam &&
        (menuIdx == MENU_CUE || menuIdx == MENU_RATE || menuIdx == MENU_LOOP)) {
      editandoParam = false;
      needDock = true;
    }
    kEstado = kBarra = kTiempo = kRate = kVol = kInfo = kLoop = -1;
    ajustarTop();
    tScroll = millis();
    offAnterior = -1;
    needFull = true;
  }

  {
    int t = snapUI.trackActual;
    if (t >= 0 && t < MAX_TRACKS && bpmDet10[t] > 0 && bpmDet10[t] != bpmAplicado10[t]) {
      bpmAplicado10[t] = bpmDet10[t];
      const float nb = bpmDet10[t] / 10.0f;
      if (fabsf(nb - bpmBase[t]) > 0.06f) {
        bpmBase[t] = nb;
        bpmManual[t] = false;
        kLoop = -1;
        toastf(false, "BPM %d.%d AUTO", bpmEfectivo10() / 10, bpmEfectivo10() % 10);
      }
    }
  }

  procesarControlesUI();

  // 30 s sin tocar nada: pantalla fuera (la música sigue). Se queda despierta mientras se analizan BPM.
  if (!pantallaOff && !snapUI.analizando && millis() - tAct > SLEEP_MS) pantallaApagar();
  if (pantallaOff) { delay(10); return; }

  gestionarZoom();
  detectarCambiosAudio();
  actualizarTitulo();
  actualizarTop();
  renderizar();
}