// ============================================================================
// FIRMWARE DE CONTROLE DO OSCILADOR DE TOCHA GMAW — VERSÃO 4.1 (ESP32 + A4988)
// Trabalho de Conclusão de Curso — Engenharia Mecânica (IFES)
// ============================================================================
//
// MODOS: SEM OSCILAÇÃO (tocha parada no centro) e ZIGUE-ZAGUE.
//
// PARÂMETROS DO OPERADOR
//   LARGURA        curso TOTAL da tocha, de um canto ao outro (o display mostra
//                  esse valor; internamente A = largura ÷ 2). A largura do cordão
//                  de solda será este curso + a largura da própria poça (~ 5 a 8 mm).
//   TEMPO OSCIL.   tempo de UMA travessia de um canto ao outro
//   PARADA ESQ/DIR tempo parado em cada canto
//   Ciclo completo = 2 × TEMPO + PARADA ESQ + PARADA DIR (aparece no display).
//   Mudar a parada NÃO muda a velocidade da travessia, e mudar o tempo NÃO
//   muda a parada: cada parâmetro faz uma coisa só.
//
// ARQUITETURA
//   Núcleo 1 — loop():  interface (display, menu, encoder, LEDs, memória).
//   Núcleo 0 — tarefa:  tempo real a 1 kHz: lê e filtra as entradas, executa o
//                       sequenciador (ida, parada, volta) e o planejador.
//   Timer 40 kHz (ISR): só gera o pulso de STEP, com inteiros.
//   O movimento não depende do display (que bloqueia o loop por até 25 ms).
//
// MOVIMENTO REPETÍVEL
//   Cada travessia é um trapézio de velocidade calculado como função exata do
//   tempo, partindo do repouso, e a fase do gerador de passo é reiniciada no
//   início de cada travessia. Resultado: a mesma sequência de passos, com o
//   mesmo número de passos para cada lado, em todos os ciclos. Não existe
//   correção de posição que possa inverter o sentido no meio da travessia.
//   Se o tempo pedido for rápido demais (limite de aceleração/velocidade), o
//   display mostra LIMITE e o tempo real. Se for lento demais, a velocidade de
//   cruzeiro nunca fica abaixo de MIN_CRUISE_SPEED_MM_S: abaixo disso o motor
//   de passo em micropasso tende a vibrar e travar.
//
// ENCODER
//   Cada linha é amostrada a 1 kHz e só muda após ficar estável alguns ms.
//   Decodificação em quadratura (repique se cancela). Fração de clique
//   incompleta é descartada após 300 ms. Clique ignorado se o eixo girou com o
//   botão pressionado ou até 100 ms antes (o eixo do EC11 aciona o botão).
//
// SEGURANÇA
//   O STOP/emergência é lido na tarefa de tempo real e desliga o driver em
//   ~6 ms, sem passar pelo loop(). Se o loop() travar por mais de 2 s, o
//   driver também é desligado. Após uma parada o ponto zero é invalidado.
//
// ANTES DE LIGAR: preencha o painel (pinhão, micropasso) e faça o teste de
// curso descrito no relatório de calibração do Serial (115200 baud).
// ============================================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <math.h>

#ifndef ESP_ARDUINO_VERSION_MAJOR
  #define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// ============================================================================
// PAINEL DE CONFIGURAÇÃO — ajuste somente aqui
// ============================================================================

// --- Pinhão e cremalheira ---------------------------------------------------
const float PINION_MODULE_MM  = 1.0;   // módulo do pinhão      << PREENCHER
const int   PINION_TEETH      = 12;    // nº de dentes          << PREENCHER
const float TRAVEL_CORRECTION = 1.0;   // ajuste fino. Comande um curso, meça o
                                        // real com paquímetro e faça:
                                        // novo = atual × (real ÷ comandado)
const float RACK_LENGTH_MM    = 250.0; // comprimento da cremalheira
const float RACK_MARGIN_MM    = 15.0;  // folga nas pontas (limite do jog)

// --- Motor e driver ---------------------------------------------------------
const int STEPS_PER_REVOLUTION = 200;  // motor 1,8°
const int MICROSTEPPING        = 16;   // TEM que bater com a fiação do driver.
                                        // A4988: MS1=MS2=MS3 em 3,3 V -> 16
                                        //        MS1=MS2 em 3,3 V e MS3 em GND -> 8
                                        //        pinos soltos -> 1 (passo inteiro!)
                                        // TMC2209: MS1/MS2 em GND -> 8
const bool INVERT_DIRECTION = false;   // inverte o sentido do motor

// --- Faixas ajustáveis pelo operador ---------------------------------------
const float AMPLITUDE_MIN_MM  = 0.25;  // A = centro até UM lado (o display mostra 2 × A)
const float AMPLITUDE_MAX_MM  = 25.0;  // curso total máximo = 50 mm
const float AMPLITUDE_STEP_MM = 0.25;  // = 0,5 mm de largura por clique
const float OSC_TIME_MIN_S    = 0.10;  // tempo de uma travessia
const float OSC_TIME_MAX_S    = 5.00;
const float OSC_TIME_STEP_S   = 0.05;
const long  DWELL_MIN_MS      = 0;
const long  DWELL_MAX_MS      = 2000;
const long  DWELL_STEP_MS     = 50;

// --- Limites dinâmicos (defina com margem do que o motor realmente aguenta) --
// Aceleração: a_max = (0,5 × F_disponível − atrito) ÷ massa_móvel. Comece baixo.
const float MAX_LINEAR_SPEED_MM_S = 200.0;
const float ACCEL_MM_S2           = 1000.0;
const float ACC_TIME_FRACTION     = 0.30;  // fração da travessia gasta acelerando...
const float ACC_TIME_MAX_S        = 0.08;  // ...limitada a este tempo (travessias
                                            // lentas não "rastejam" durante a rampa)
const float MIN_CRUISE_SPEED_MM_S = 4.0;   // velocidade mínima de cruzeiro. O display
                                            // mostra a velocidade (v ... mm/s): anote a
                                            // velocidade em que o motor começa a vibrar
                                            // e coloque este valor acima dela
const float RETURN_SPEED_MM_S     = 20.0;  // retorno ao zero
const float RETURN_ACCEL_MM_S2    = 300.0;
const float FINISH_SPEED_STEPS    = 300.0; // acerto dos últimos passos (passos/s)

// --- Jog do ponto zero ------------------------------------------------------
const float JOG_MM_PER_CLICK = 0.2;
const float JOG_FAST_FACTOR  = 5.0;        // giro rápido anda 5x por clique
const float JOG_SPEED_MM_S   = 20.0;
const float JOG_ACCEL_MM_S2  = 300.0;

// --- Encoder e botões -------------------------------------------------------
const int  ENCODER_COUNTS_PER_CLICK = 4;     // EC11 comum = 4; se girar 1 clique
                                              // andar 2 itens, use 8; se precisar
                                              // girar 2 cliques por item, use 2
const bool ENCODER_REVERSE = false;          // inverte o sentido de rotação
const uint8_t FILTER_ENC_MS     = 3;
const uint8_t FILTER_SW_MS      = 15;
const uint8_t FILTER_MODE_MS    = 30;
const uint8_t FILTER_TRIGGER_MS = 15;
const uint8_t FILTER_STOP_MS    = 5;
const unsigned long LONG_PRESS_MS    = 3000;
const unsigned long CLICK_MIN_MS     = 40;
const unsigned long CLICK_LOCKOUT_MS = 100;  // clique logo após girar é ignorado

// --- Segurança --------------------------------------------------------------
const bool RECALIBRATE_AFTER_STOP = true;    // exige novo ponto zero após parada
const float LIMIT_MARGIN_MM = 1.5;
const uint32_t LOOP_TIMEOUT_MS = 2000;

// --- Teste de curso / repetibilidade (botão do encoder 3 s, em configuração) -
const int TEST_CYCLES = 5;

// --- Base de tempo do gerador de passo --------------------------------------
const uint32_t TICK_HZ = 40000;              // até 18.000 passos/s

// ============================================================================
// GRANDEZAS DERIVADAS
// ============================================================================
const float PINION_PITCH_DIAMETER_MM = PINION_MODULE_MM * PINION_TEETH;
const float TRAVEL_PER_REV_MM   = PI * PINION_PITCH_DIAMETER_MM * TRAVEL_CORRECTION;
const long  STEPS_PER_REV_EFFECTIVE = (long)STEPS_PER_REVOLUTION * MICROSTEPPING;
const float STEPS_PER_MM        = STEPS_PER_REV_EFFECTIVE / TRAVEL_PER_REV_MM;
const float MM_PER_STEP         = 1.0f / STEPS_PER_MM;
const float MAX_STEP_RATE       = TICK_HZ * 0.45f;
const float SPEED_CAP_MM_S      = (MAX_LINEAR_SPEED_MM_S < MAX_STEP_RATE / STEPS_PER_MM)
                                  ? MAX_LINEAR_SPEED_MM_S : (MAX_STEP_RATE / STEPS_PER_MM);

// ============================================================================
// PINOS
// ============================================================================
#define STEP_PIN 18
#define DIR_PIN  19
#define EN_PIN   23   // ativo em LOW

#define MODE_SWITCH_PIN    4   // LOW = Configuração, HIGH = Execução
#define EMERGENCY_STOP_PIN 2   // ativo em LOW
#define STOP_BUTTON_PIN    5   // ativo em LOW
#define TRIGGER_PIN        13  // LOW = gatilho pressionado

#define ENCODER_CLK 32
#define ENCODER_DT  33
#define ENCODER_SW  25

#define LED_CONFIG    26
#define LED_AMPLITUDE 27
#define LED_TIME      14
#define LED_DWELL     12

#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SCREEN_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Preferences prefs;

// ============================================================================
// TIPOS E ESTADO COMPARTILHADO
// ============================================================================
enum SeqState : uint8_t { SQ_IDLE = 0, SQ_TO_EDGE, SQ_DWELL, SQ_RETURN };
enum ConfigParam { PARAM_ZERO = 0, PARAM_AMPLITUDE, PARAM_TIME,
                   PARAM_DWELL_LEFT, PARAM_DWELL_RIGHT, PARAM_MODE, PARAM_COUNT };

struct MotionParams {
  bool     osc;                   // true = zigue-zague
  long     ampSteps;
  float    vTravel, aTravel;      // travessia (passos/s e passos/s²)
  uint32_t dwellLms, dwellRms;
  float    vReturn, aReturn;
  float    vJog, aJog;
};

portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
MotionParams gParams;

// --- ISR <-> tarefa (somente inteiros)
volatile long     gPos = 0;
volatile long     gTarget = 0;
volatile bool     gHoldAtTarget = true;
volatile uint32_t gInc = 0;
volatile int8_t   gDir = 1;
volatile bool     gEnabled = false;
volatile long     gLimitMin = -1000000, gLimitMax = 1000000;
volatile uint32_t gAcc = 0;
volatile int8_t   gDirLevel = 0;
volatile bool     gPulseHigh = false;

// --- tarefa -> loop
volatile bool    gEmergency = false;
volatile bool    gInConfig = true;
volatile bool    gInTrigger = false;
volatile bool    gInEncSw = false;
volatile long    gEncCounts = 0;
volatile uint8_t gSeqState = SQ_IDLE;
volatile bool    gTestActive = false;
volatile int     gTestCycles = 0;

// --- loop -> tarefa
volatile bool     gTestRequest = false;
volatile long     gJogAccum = 0;
volatile bool     gCalibrated = false;
volatile long     gZeroPos = 0;
volatile uint32_t gLoopBeat = 0;

// ============================================================================
// ISR DO TIMER — gerador de passo por acumulador de fase (DDS)
// Cada tick soma gInc a um acumulador de 32 bits; o estouro gera um passo.
// ============================================================================
void IRAM_ATTR onMotionTick() {
  // O pulso de STEP dura 1 tick. O acumulador de fase avança em TODOS os ticks,
  // inclusive no que apaga o pulso; como a taxa máxima é 0,45 passo/tick, dois
  // estouros nunca ocorrem em ticks seguidos, então STEP sempre fica em LOW
  // por pelo menos 1 tick entre passos.
  if (gPulseHigh) {
    digitalWrite(STEP_PIN, LOW);
    gPulseHigh = false;
  }
  if (!gEnabled) return;
  uint32_t inc = gInc;
  if (inc == 0) return;

  int8_t dir = gDir;
  if (dir != gDirLevel) {                 // troca de sentido: DIR agora, passo depois
    digitalWrite(DIR_PIN, ((dir > 0) != INVERT_DIRECTION) ? HIGH : LOW);
    gDirLevel = dir;
    return;
  }

  uint32_t prev = gAcc;
  gAcc = prev + inc;
  if (gAcc >= prev) return;               // sem estouro = sem passo neste tick

  long p = gPos;
  if (dir > 0 && p >= gLimitMax) return;  // fim de curso por software
  if (dir < 0 && p <= gLimitMin) return;
  if (gHoldAtTarget && p == gTarget) return;  // nunca ultrapassa o alvo

  digitalWrite(STEP_PIN, HIGH);
  gPulseHigh = true;
  gPos = p + dir;
}

// ============================================================================
// TAREFA DE TEMPO REAL (1 kHz, núcleo 0)
// ============================================================================

// --- entradas filtradas ------------------------------------------------------
struct Deb { bool st; uint8_t cnt; };
static Deb dA, dB, dSw, dMode, dTrig, dStop;
static bool dInit = false;
static uint8_t encPrev = 0;
static bool stopActive = false;
static uint32_t stopReleasedMs = 0;

// índice = (estado anterior << 2) | estado atual, estado = (A << 1) | B
static const int8_t QDEC[16] = { 0,-1, 1, 0,  1, 0, 0,-1, -1, 0, 0, 1,  0, 1,-1, 0 };

// Atenção: a IDE do Arduino gera protótipos no topo do arquivo, antes dos tipos
// definidos aqui; por isso nenhuma função recebe struct/enum por parâmetro.
static inline bool debounce(bool &st, uint8_t &cnt, bool raw, uint8_t thr) {
  if (raw == st) cnt = 0;
  else if (++cnt >= thr) { st = raw; cnt = 0; }
  return st;
}

static void sampleInputs() {
  bool a = digitalRead(ENCODER_CLK) == HIGH;
  bool b = digitalRead(ENCODER_DT) == HIGH;
  bool sw = digitalRead(ENCODER_SW) == LOW;
  bool mode = digitalRead(MODE_SWITCH_PIN) == LOW;
  bool trig = digitalRead(TRIGGER_PIN) == LOW;
  bool stp = (digitalRead(EMERGENCY_STOP_PIN) == LOW) || (digitalRead(STOP_BUTTON_PIN) == LOW);

  if (!dInit) {                           // primeira leitura: assume o estado real
    dA.st = a; dB.st = b; dSw.st = sw; dMode.st = mode; dTrig.st = trig; dStop.st = false;
    dA.cnt = dB.cnt = dSw.cnt = dMode.cnt = dTrig.cnt = dStop.cnt = 0;
    encPrev = (a ? 2 : 0) | (b ? 1 : 0);
    gInConfig = mode;
    dInit = true;
  }

  bool as = debounce(dA.st, dA.cnt, a, FILTER_ENC_MS);
  bool bs = debounce(dB.st, dB.cnt, b, FILTER_ENC_MS);
  uint8_t cur = (as ? 2 : 0) | (bs ? 1 : 0);
  if (cur != encPrev) {
    gEncCounts = gEncCounts + QDEC[(encPrev << 2) | cur];
    encPrev = cur;
  }

  gInEncSw   = debounce(dSw.st, dSw.cnt, sw, FILTER_SW_MS);
  gInConfig  = debounce(dMode.st, dMode.cnt, mode, FILTER_MODE_MS);
  gInTrigger = debounce(dTrig.st, dTrig.cnt, trig, FILTER_TRIGGER_MS);
  stopActive = debounce(dStop.st, dStop.cnt, stp, FILTER_STOP_MS);
}

// --- planejador --------------------------------------------------------------
enum PlanMode : uint8_t { PM_P2P = 0, PM_TRAP };
static PlanMode pm = PM_P2P;
static long   p2pTarget = 0;
static float  p2pV = 100.0f, p2pA = 1000.0f;
static float  gVel = 0.0f;                 // velocidade atual (passos/s, com sinal)
static const float V_MIN = 20.0f;          // velocidade mínima do planejador iterativo
// trapézio analítico (travessias): a velocidade é função exata do tempo
static float trapV = 0, trapA = 0, trapTacc = 0, trapTc = 0, trapT = 0, trapD = 0, trapEl = 0;
static int   trapDir = 1;

static void applyVelocity(float v) {
  float av = fabsf(v);
  if (av < 0.5f) { gInc = 0; return; }
  if (av > MAX_STEP_RATE) av = MAX_STEP_RATE;
  gDir = (v > 0) ? 1 : -1;
  gInc = (uint32_t)(av * (4294967296.0f / (float)TICK_HZ));
}

// Planejador iterativo (jog, retorno ao zero, manter posição): aceita
// velocidade inicial diferente de zero e inversão de sentido.
static void p2pGo(long target, float v, float a) {
  pm = PM_P2P;
  p2pTarget = target;
  p2pV = v; p2pA = a;
  gTarget = target;
  gHoldAtTarget = true;
}

static bool moveDone() {
  if (pm == PM_P2P)  return (p2pTarget - gPos) == 0;
  return trapEl >= trapT && (p2pTarget - gPos) == 0;
}

static void planP2P(float dt) {
  long dist = p2pTarget - gPos;
  float adist = fabsf((float)dist);
  float s = (dist > 0) ? 1.0f : ((dist < 0) ? -1.0f : 0.0f);
  float vDes = 0.0f;
  if (s != 0.0f) {
    if (gVel * s < -1.0f) vDes = 0.0f;                    // freia antes de inverter
    else {
      float vBrake = sqrtf(2.0f * p2pA * adist);
      vDes = s * ((p2pV < vBrake) ? p2pV : vBrake);
    }
  }
  float dv = p2pA * dt;
  if (gVel < vDes - dv)      gVel += dv;
  else if (gVel > vDes + dv) gVel -= dv;
  else                       gVel = vDes;
  if (s != 0.0f && vDes != 0.0f && fabsf(gVel) < V_MIN) gVel = s * V_MIN;
  if (s == 0.0f) gVel = 0.0f;
  applyVelocity(gVel);
}

// Trapézio simétrico a partir do repouso: acelera a 'a' até 'v', cruza, freia.
// A fase do gerador de passo é reiniciada, então toda travessia gera a mesma
// sequência de passos.
static void trapGo(long target, float v, float a) {
  long D = target - gPos;
  trapDir = (D >= 0) ? 1 : -1;
  trapD = fabsf((float)D);
  float tacc = v / a;
  if (trapD >= v * tacc) { trapV = v; trapTacc = tacc; trapTc = trapD / v - tacc; }
  else { trapV = sqrtf(a * trapD); trapTacc = trapV / a; trapTc = 0.0f; }   // triangular
  trapA = a;
  trapT = 2.0f * trapTacc + trapTc;
  trapEl = 0.0f;
  pm = PM_TRAP;
  p2pTarget = target;
  gTarget = target;
  gHoldAtTarget = true;
  if (gInc == 0) gAcc = 0x80000000u;                      // arredonda ao passo mais próximo
}

static void planTrap(float dt) {
  trapEl += dt;
  float t = trapEl, vel;
  if (t >= trapT)                  vel = 0.0f;
  else if (t < trapTacc)           vel = trapA * t;
  else if (t < trapTacc + trapTc)  vel = trapV;
  else                             vel = trapA * (trapT - t);
  float v = (float)trapDir * vel;
  if (t >= trapT) {                                       // acerto final: sempre rumo ao alvo
    long rem = p2pTarget - gPos;
    v = (rem == 0) ? 0.0f : ((rem > 0) ? FINISH_SPEED_STEPS : -FINISH_SPEED_STEPS);
  }
  gVel = v;
  applyVelocity(v);
}

// Travessia: trapézio analítico se o eixo está parado; senão, iterativo.
static void startTransit(long target, float v, float a) {
  if (fabsf(gVel) < 30.0f) trapGo(target, v, a);
  else p2pGo(target, v, a);
}

// --- sequenciador ------------------------------------------------------------
static SeqState seq = SQ_IDLE;
static bool     seqRight = true;
static bool     seqStopReq = false;
static int      seqCycles = 0;
static uint32_t dwellEndMs = 0;
static long     jogMin = -100000, jogMax = 100000;

static long takeJog() {
  portENTER_CRITICAL(&sharedMux);
  long j = gJogAccum;
  gJogAccum = 0;
  portEXIT_CRITICAL(&sharedMux);
  return j;
}

static void emergencyEnter() {
  gEnabled = false;
  digitalWrite(EN_PIN, HIGH);
  gInc = 0;
  gVel = 0.0f;
  seq = SQ_IDLE; seqStopReq = false;
  gSeqState = SQ_IDLE;
  gTestActive = false; gTestRequest = false;
  pm = PM_P2P;
  gEmergency = true;
}

static void emergencyLeave() {
  p2pTarget = gPos;
  gTarget = gPos;
  gHoldAtTarget = true;
  gVel = 0.0f;
  gAcc = 0;
  if (RECALIBRATE_AFTER_STOP) gCalibrated = false;
  gEnabled = true;
  digitalWrite(EN_PIN, LOW);
  gEmergency = false;
}

void motionTick(uint32_t nowUs, uint32_t nowMs) {
  static uint32_t lastUs = 0;
  float dt = (lastUs == 0) ? 0.001f : (float)(nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;
  if (dt <= 0.0f || dt > 0.02f) dt = 0.001f;

  sampleInputs();

  // ---- emergência / watchdog do loop ------------------------------------
  uint32_t beat = gLoopBeat;
  bool loopDead = (beat != 0) && ((nowMs - beat) > LOOP_TIMEOUT_MS);
  if (!gEmergency) {
    if (stopActive || loopDead) emergencyEnter();
  } else {
    if (stopActive) stopReleasedMs = nowMs;
    bool released = !stopActive && ((nowMs - stopReleasedMs) >= 50);
    if (released && !loopDead) emergencyLeave();
  }
  if (gEmergency) return;

  MotionParams P;
  portENTER_CRITICAL(&sharedMux);
  P = gParams;
  portEXIT_CRITICAL(&sharedMux);

  const bool cfg = gInConfig;
  const bool cal = gCalibrated;
  const long zero = gZeroPos;

  // ---- limites por software ------------------------------------------------
  if (!cfg && cal) {
    long m = lroundf(LIMIT_MARGIN_MM * STEPS_PER_MM);
    gLimitMin = zero - P.ampSteps - m;
    gLimitMax = zero + P.ampSteps + m;
  } else {
    gLimitMin = jogMin;
    gLimitMax = jogMax;
  }

  // ---- pedido de teste -------------------------------------------------------
  if (gTestRequest) {
    gTestRequest = false;
    if (cfg && cal && seq == SQ_IDLE && P.osc && !gTestActive) {
      gTestActive = true;
      gTestCycles = 0;
    }
  }
  if (gTestActive && !cfg) gTestActive = false;           // sair do teste ao ir para execução

  bool wantRun;
  if (gTestActive) wantRun = true;
  else wantRun = (!cfg) && cal && gInTrigger && P.osc;

  // ---- sequenciador ------------------------------------------------------------
  switch (seq) {
    case SQ_IDLE:
      if (wantRun) {
        seqStopReq = false; seqCycles = 0; seqRight = true;
        startTransit(zero + P.ampSteps, P.vTravel, P.aTravel);
        seq = SQ_TO_EDGE;
      } else if (!cfg && cal) {
        if (pm != PM_P2P || p2pTarget != zero) p2pGo(zero, P.vReturn, P.aReturn);   // segura no zero
      } else if (cfg) {
        long j = takeJog();
        if (j != 0 && pm == PM_P2P) {
          long t = p2pTarget + j;
          if (t < jogMin) t = jogMin;
          if (t > jogMax) t = jogMax;
          p2pGo(t, P.vJog, P.aJog);
        }
      }
      break;

    case SQ_TO_EDGE:
      if (!wantRun) seqStopReq = true;
      if (moveDone()) {
        if (!seqRight) {
          seqCycles++;
          if (gTestActive) {
            gTestCycles = seqCycles;
            if (seqCycles >= TEST_CYCLES) seqStopReq = true;
          }
        }
        if (seqStopReq) {
          p2pGo(zero, P.vReturn, P.aReturn);
          seq = SQ_RETURN;
        } else {
          dwellEndMs = nowMs + (seqRight ? P.dwellRms : P.dwellLms);
          seq = SQ_DWELL;
        }
      }
      break;

    case SQ_DWELL:
      if (!wantRun) seqStopReq = true;
      if (seqStopReq) {
        p2pGo(zero, P.vReturn, P.aReturn);
        seq = SQ_RETURN;
      } else if ((int32_t)(nowMs - dwellEndMs) >= 0) {
        seqRight = !seqRight;
        startTransit(seqRight ? zero + P.ampSteps : zero - P.ampSteps, P.vTravel, P.aTravel);
        seq = SQ_TO_EDGE;
      }
      break;

    case SQ_RETURN:
      if (moveDone()) {
        seq = SQ_IDLE;
        seqStopReq = false;
        gTestActive = false;
      }
      break;
  }
  gSeqState = seq;

  if (pm == PM_P2P) planP2P(dt);
  else              planTrap(dt);
}

void motionTask(void *arg) {
  (void)arg;
  TickType_t period = pdMS_TO_TICKS(1);
  if (period < 1) period = 1;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, period);
    motionTick(micros(), millis());
  }
}

// ============================================================================
// CINEMÁTICA (loop) — perfil que cumpre amplitude e tempo de travessia
// ============================================================================
float amplitudeMm = 2.0f;
float oscTimeS = 0.50f;
long  dwellLeftMs = 200;
long  dwellRightMs = 200;
bool  oscillationOn = true;
uint8_t limitKind = 0;        // 0 = ok, 1 = tempo rápido demais, 2 = lento demais
float tEffectiveS = 0.5f;
float vCruiseMmS = 0.0f;
float cycleS = 1.0f;
bool  paramsDirty = true;

// Trapézio simétrico que percorre d (mm) em exatamente t (s), com a menor
// aceleração possível. v em mm/s, a em mm/s².
static bool solveTrapezoid(float d, float t, float aMax, float vMax, float &v, float &a) {
  if (t <= 0.0f) return false;
  float tacc = ACC_TIME_FRACTION * t;
  if (tacc > ACC_TIME_MAX_S) tacc = ACC_TIME_MAX_S;
  float aReq = d / ((t - tacc) * tacc);
  if (aReq > aMax) {
    float disc = t * t - 4.0f * d / aMax;
    if (disc < 0.0f) return false;                        // nem o triângulo cabe
    tacc = 0.5f * (t - sqrtf(disc));
    aReq = aMax;
  }
  float vReq = d / (t - tacc);
  if (vReq > vMax) return false;
  v = vReq; a = aReq;
  return true;
}

// Travessia mais rápida possível com os limites de velocidade e aceleração.
static void fastestTransit(float d, float aMax, float vMax, float &t, float &v, float &a) {
  a = aMax;
  if (d >= vMax * vMax / aMax) { v = vMax; t = d / vMax + vMax / aMax; }
  else { v = sqrtf(aMax * d); t = 2.0f * sqrtf(d / aMax); }
}

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float roundTo(float x, float step) { return roundf(x / step) * step; }

void recomputeKinematics() {
  const float A = amplitudeMm;
  const float d = 2.0f * A;
  const float dL = dwellLeftMs / 1000.0f;
  const float dR = dwellRightMs / 1000.0f;
  float t = oscTimeS;
  float v = RETURN_SPEED_MM_S, a = RETURN_ACCEL_MM_S2;
  limitKind = 0;

  if (oscillationOn) {
    float tMaxEff = d / MIN_CRUISE_SPEED_MM_S + ACC_TIME_MAX_S;
    if (t > tMaxEff) { t = tMaxEff; limitKind = 2; }      // evita velocidade de rastejo
    if (!solveTrapezoid(d, t, ACCEL_MM_S2, SPEED_CAP_MM_S, v, a)) {
      float tf;
      fastestTransit(d, ACCEL_MM_S2, SPEED_CAP_MM_S, tf, v, a);
      t = tf; limitKind = 1;
    }
  }
  tEffectiveS = t;
  vCruiseMmS = oscillationOn ? v : 0.0f;
  cycleS = 2.0f * t + dL + dR;

  MotionParams P;
  P.osc = oscillationOn;
  P.ampSteps = lroundf(A * STEPS_PER_MM);
  P.vTravel = v * STEPS_PER_MM;
  P.aTravel = a * STEPS_PER_MM;
  P.dwellLms = (uint32_t)dwellLeftMs;
  P.dwellRms = (uint32_t)dwellRightMs;
  P.vReturn = RETURN_SPEED_MM_S * STEPS_PER_MM;
  P.aReturn = RETURN_ACCEL_MM_S2 * STEPS_PER_MM;
  P.vJog = JOG_SPEED_MM_S * STEPS_PER_MM;
  P.aJog = JOG_ACCEL_MM_S2 * STEPS_PER_MM;

  portENTER_CRITICAL(&sharedMux);
  gParams = P;
  portEXIT_CRITICAL(&sharedMux);
  paramsDirty = false;
}

// ============================================================================
// MEMÓRIA (NVS) — parâmetros do operador. O ponto zero NÃO é salvo.
// ============================================================================
static bool settingsDirty = false;
static uint32_t settingsChangedMs = 0;

void loadSettings() {
  prefs.begin("oscgmaw4", false);
  amplitudeMm  = clampf(prefs.getFloat("amp", amplitudeMm), AMPLITUDE_MIN_MM, AMPLITUDE_MAX_MM);
  oscTimeS     = clampf(prefs.getFloat("tmo", oscTimeS), OSC_TIME_MIN_S, OSC_TIME_MAX_S);
  dwellLeftMs  = (long)clampf((float)prefs.getLong("dwl", dwellLeftMs), (float)DWELL_MIN_MS, (float)DWELL_MAX_MS);
  dwellRightMs = (long)clampf((float)prefs.getLong("dwr", dwellRightMs), (float)DWELL_MIN_MS, (float)DWELL_MAX_MS);
  oscillationOn = prefs.getUChar("osc", oscillationOn ? 1 : 0) != 0;
  prefs.end();
}

void saveSettingsIfNeeded(uint32_t now) {
  if (!settingsDirty || (now - settingsChangedMs) < 3000) return;
  if (!gInConfig || gTestActive || gSeqState != SQ_IDLE) return;   // só com o motor parado
  prefs.begin("oscgmaw4", false);
  prefs.putFloat("amp", amplitudeMm);
  prefs.putFloat("tmo", oscTimeS);
  prefs.putLong("dwl", dwellLeftMs);
  prefs.putLong("dwr", dwellRightMs);
  prefs.putUChar("osc", oscillationOn ? 1 : 0);
  prefs.end();
  settingsDirty = false;
}

static void markChanged(uint32_t now) {
  paramsDirty = true;
  settingsDirty = true;
  settingsChangedMs = now;
}

// ============================================================================
// ENCODER E BOTÃO (lado da interface)
// ============================================================================
int  selectedParam = PARAM_ZERO;
bool editingParam = false;
static long zeroEditOrigin = 0;          // destino do motor quando o ajuste do centro começou

static long encAccum = 0;
static uint32_t encLastActivityMs = 0;
static uint32_t lastEncMoveMs = 0;
static uint32_t prevClickMs = 0;
static bool rotatedDuringPress = false;
static bool lastSw = false;
static uint32_t swPressMs = 0;
static bool longHandled = false;

static long takeEncoderCounts() {
  portENTER_CRITICAL(&sharedMux);
  long c = gEncCounts;
  gEncCounts = 0;
  portEXIT_CRITICAL(&sharedMux);
  return c;
}

static void addJog(long steps) {
  portENTER_CRITICAL(&sharedMux);
  gJogAccum = gJogAccum + steps;
  portEXIT_CRITICAL(&sharedMux);
}

// destino atual do motor, incluindo jog ainda não consumido pela tarefa
static long commandedTarget() {
  portENTER_CRITICAL(&sharedMux);
  long t = gTarget + gJogAccum;
  portEXIT_CRITICAL(&sharedMux);
  return t;
}

void processEncoder(uint32_t now) {
  long raw = takeEncoderCounts();
  if (raw != 0) {
    encAccum += raw;
    encLastActivityMs = now;
    lastEncMoveMs = now;                        // qualquer movimento do eixo conta
    if (gInEncSw) rotatedDuringPress = true;
  } else if (encAccum != 0 && (now - encLastActivityMs) > 300) encAccum = 0;   // fração = ruído

  int clicks = 0;
  while (encAccum >= ENCODER_COUNTS_PER_CLICK)  { encAccum -= ENCODER_COUNTS_PER_CLICK; clicks++; }
  while (encAccum <= -ENCODER_COUNTS_PER_CLICK) { encAccum += ENCODER_COUNTS_PER_CLICK; clicks--; }
  if (ENCODER_REVERSE) clicks = -clicks;
  if (clicks > 3) clicks = 3;                                                 // limita rajadas
  if (clicks < -3) clicks = -3;
  if (clicks == 0) return;

  bool fast = (now - prevClickMs) < 90;
  prevClickMs = now;
  if (!gInConfig || gTestActive || gEmergency) return;

  if (!editingParam) {
    selectedParam = ((selectedParam + clicks) % PARAM_COUNT + PARAM_COUNT) % PARAM_COUNT;
    return;
  }

  switch (selectedParam) {
    case PARAM_ZERO: {
      static float jogFrac = 0.0f;
      float mm = JOG_MM_PER_CLICK * (fast ? JOG_FAST_FACTOR : 1.0f);
      jogFrac += clicks * mm * STEPS_PER_MM;
      long whole = lroundf(jogFrac);
      jogFrac -= (float)whole;
      if (whole != 0) addJog(whole);
      break;
    }
    case PARAM_AMPLITUDE:
      amplitudeMm = clampf(roundTo(amplitudeMm + clicks * AMPLITUDE_STEP_MM, AMPLITUDE_STEP_MM),
                           AMPLITUDE_MIN_MM, AMPLITUDE_MAX_MM);
      markChanged(now);
      break;
    case PARAM_TIME:
      oscTimeS = clampf(roundTo(oscTimeS + clicks * OSC_TIME_STEP_S, OSC_TIME_STEP_S),
                        OSC_TIME_MIN_S, OSC_TIME_MAX_S);
      markChanged(now);
      break;
    case PARAM_DWELL_LEFT:
      dwellLeftMs += clicks * DWELL_STEP_MS;
      if (dwellLeftMs < DWELL_MIN_MS) dwellLeftMs = DWELL_MIN_MS;
      if (dwellLeftMs > DWELL_MAX_MS) dwellLeftMs = DWELL_MAX_MS;
      markChanged(now);
      break;
    case PARAM_DWELL_RIGHT:
      dwellRightMs += clicks * DWELL_STEP_MS;
      if (dwellRightMs < DWELL_MIN_MS) dwellRightMs = DWELL_MIN_MS;
      if (dwellRightMs > DWELL_MAX_MS) dwellRightMs = DWELL_MAX_MS;
      markChanged(now);
      break;
    default:                                    // PARAM_MODE: qualquer clique alterna
      oscillationOn = !oscillationOn;
      markChanged(now);
      break;
  }
}

void processEncoderButton(uint32_t now) {
  bool sw = gInEncSw;
  if (sw && !lastSw) { swPressMs = now; longHandled = false; rotatedDuringPress = false; }

  if (!sw && lastSw) {                                    // soltou
    bool valid = !longHandled && !rotatedDuringPress &&
                 (now - swPressMs) >= CLICK_MIN_MS &&
                 (int32_t)(swPressMs - lastEncMoveMs) > (int32_t)CLICK_LOCKOUT_MS;
    if (valid && gInConfig && !gTestActive && !gEmergency) {
      if (!editingParam) {
        editingParam = true;
        if (selectedParam == PARAM_ZERO) zeroEditOrigin = commandedTarget();
      } else {
        if (selectedParam == PARAM_ZERO) {
          gZeroPos = commandedTarget();                   // o centro é o DESTINO do ajuste;
          gCalibrated = true;                             // o motor termina o movimento ali
        }
        editingParam = false;
      }
    }
  }

  if (sw && !longHandled && !rotatedDuringPress && (now - swPressMs) > LONG_PRESS_MS) {
    longHandled = true;
    if (gInConfig && gCalibrated && !gTestActive && !gEmergency) gTestRequest = true;
  }
  lastSw = sw;
}

// ============================================================================
// LEDs E DISPLAY
// ============================================================================
void updateLEDs() {
  bool cfg = gInConfig;
  bool dwellSel = (selectedParam == PARAM_DWELL_LEFT || selectedParam == PARAM_DWELL_RIGHT);
  digitalWrite(LED_CONFIG,    cfg ? HIGH : LOW);
  digitalWrite(LED_AMPLITUDE, (cfg && selectedParam == PARAM_AMPLITUDE) ? HIGH : LOW);
  digitalWrite(LED_TIME,      (cfg && selectedParam == PARAM_TIME) ? HIGH : LOW);
  digitalWrite(LED_DWELL,     (cfg && dwellSel) ? HIGH : LOW);
}

static void drawEmergencyScreen() {
  display.setTextSize(2);
  display.setCursor(4, 0);  display.print("PARADA");
  display.setCursor(4, 18); display.print("GERAL");
  display.drawLine(0, 36, 128, 36, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 42); display.print("Solte STOP/EMERG.");
  if (RECALIBRATE_AFTER_STOP) { display.setCursor(0, 54); display.print("Refaca o ponto zero"); }
}

static void drawLimitLine() {
  display.setTextSize(1);
  display.setCursor(0, 54);
  if (limitKind == 1)      { display.print("LIMITE: tempo real "); display.print(tEffectiveS, 2); display.print("s"); }
  else if (limitKind == 2) { display.print("LIMITE: tempo max "); display.print(tEffectiveS, 2); display.print("s"); }
}

static void drawConfigScreen() {
  const char* label;
  switch (selectedParam) {
    case PARAM_ZERO:        label = "PONTO ZERO (CENTRO)"; break;
    case PARAM_AMPLITUDE:   label = "LARGURA (CURSO)"; break;
    case PARAM_TIME:        label = "TEMPO OSCIL.";  break;
    case PARAM_DWELL_LEFT:  label = "PARADA ESQ";   break;
    case PARAM_DWELL_RIGHT: label = "PARADA DIR";   break;
    default:                label = "MODO";         break;
  }
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print("OSCILADOR GMAW");
  display.setCursor(98, 0); display.print(editingParam ? "AJUST" : "NAV");
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  display.setCursor(0, 16); display.print(label);

  display.setTextSize(2);
  display.setCursor(0, 30);
  switch (selectedParam) {
    case PARAM_ZERO: {
      float rel;
      if (editingParam)      rel = (commandedTarget() - zeroEditOrigin) * MM_PER_STEP;
      else if (gCalibrated)  rel = (gPos - gZeroPos) * MM_PER_STEP;
      else                   rel = 0.0f;
      if (rel >= 0) display.print("+");
      display.print(rel, 2); display.print("mm");
      break;
    }
    case PARAM_AMPLITUDE: display.print(2.0f * amplitudeMm, 1); display.print("mm"); break;
    case PARAM_TIME:      display.print(oscTimeS, 2); display.print("s"); break;
    case PARAM_DWELL_LEFT:  display.print(dwellLeftMs / 1000.0, 2);  display.print("s"); break;
    case PARAM_DWELL_RIGHT: display.print(dwellRightMs / 1000.0, 2); display.print("s"); break;
    default: display.print(oscillationOn ? "ZIGZAG" : "SEM OSC"); break;
  }

  display.setTextSize(1);
  display.setCursor(0, 46);
  switch (selectedParam) {
    case PARAM_ZERO:      display.print(editingParam ? "gire e aperte p/ gravar" : "aperte para ajustar"); break;
    case PARAM_AMPLITUDE: display.print("de canto a canto"); break;
    case PARAM_TIME:
      display.print("v"); display.print(vCruiseMmS, 1); display.print("mm/s ciclo "); display.print(cycleS, 2);
      break;
    default: break;
  }
  if (limitKind != 0) drawLimitLine();
  else if (!gCalibrated) { display.setCursor(0, 56); display.print("CALIBRE O ZERO"); }
}

static void drawRunScreen() {
  display.setTextSize(1);
  display.setCursor(0, 0);
  if (!gCalibrated)               display.print("AGUARDANDO ZERO");
  else if (gSeqState == SQ_IDLE)  display.print("PRONTO");
  else                            display.print("OSCILANDO");
  display.setCursor(80, 0); display.print(oscillationOn ? "ZIGZAG" : "SEM OSC");
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);

  display.setCursor(0, 16);
  display.print("L "); display.print(2.0f * amplitudeMm, 1); display.print("mm  v");
  display.print(vCruiseMmS, 1);
  display.setCursor(0, 28);
  display.print("T "); display.print(oscTimeS, 2); display.print("s  ciclo "); display.print(cycleS, 2);
  display.setCursor(0, 40);
  display.print("P esq "); display.print(dwellLeftMs / 1000.0, 2);
  display.print(" dir "); display.print(dwellRightMs / 1000.0, 2);
  if (limitKind != 0) drawLimitLine();
  else if (gSeqState != SQ_IDLE) { display.setCursor(0, 54); display.print("RUN"); }
}

static void drawTestScreen() {
  display.setTextSize(1);
  display.setCursor(0, 0); display.print("TESTE DE REPETIBILIDADE");
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(40, 26);
  display.print(gTestCycles); display.print("/"); display.print(TEST_CYCLES);
  display.setTextSize(1);
  display.setCursor(0, 54); display.print("confira se volta ao zero");
}

static uint32_t lastDisplayMs = 0;
void updateDisplay(uint32_t now) {
  if (now - lastDisplayMs < 250) return;
  lastDisplayMs = now;
  display.clearDisplay();
  if (gEmergency)        drawEmergencyScreen();
  else if (gTestActive)  drawTestScreen();
  else if (gInConfig)    drawConfigScreen();
  else                   drawRunScreen();
  display.display();
}

// ============================================================================
// SETUP E LOOP
// ============================================================================
void setupOLED() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    for (;;) { delay(1000); }
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.display();
}

void setupMotionTimer() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  hw_timer_t *t = timerBegin(1000000);
  timerAttachInterrupt(t, &onMotionTick);
  timerAlarm(t, 1000000UL / TICK_HZ, true, 0);
#else
  hw_timer_t *t = timerBegin(0, 80, true);
  timerAttachInterrupt(t, &onMotionTick, true);
  timerAlarmWrite(t, 1000000UL / TICK_HZ, true);
  timerAlarmEnable(t);
#endif
}

void printCalibrationReport() {
  Serial.println(F("=== Oscilador GMAW v4 - calibracao ==="));
  Serial.print(F("Diam. primitivo (mm):      ")); Serial.println(PINION_PITCH_DIAMETER_MM, 3);
  Serial.print(F("Avanco por volta (mm):     ")); Serial.println(TRAVEL_PER_REV_MM, 3);
  Serial.print(F("Micropasso:                1/")); Serial.println(MICROSTEPPING);
  Serial.print(F("PASSOS POR MM:             ")); Serial.println(STEPS_PER_MM, 3);
  Serial.print(F("Resolucao (mm/passo):      ")); Serial.println(MM_PER_STEP, 5);
  Serial.print(F("Vel. max efetiva (mm/s):   ")); Serial.println(SPEED_CAP_MM_S, 1);
  Serial.print(F("Taxa max de passos (/s):   ")); Serial.println(MAX_STEP_RATE, 0);
  Serial.print(F("Amplitude max (mm):        ")); Serial.println(AMPLITUDE_MAX_MM, 1);
  Serial.println(F("Confira MS1/MS2/MS3 do driver com o micropasso acima."));
  Serial.println(F("======================================="));
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);                    // driver desligado durante o setup
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);

  pinMode(MODE_SWITCH_PIN, INPUT_PULLUP);
  pinMode(EMERGENCY_STOP_PIN, INPUT_PULLUP);
  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);
  pinMode(TRIGGER_PIN, INPUT_PULLUP);
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  pinMode(LED_CONFIG, OUTPUT);
  pinMode(LED_AMPLITUDE, OUTPUT);
  pinMode(LED_TIME, OUTPUT);
  pinMode(LED_DWELL, OUTPUT);

  loadSettings();
  setupOLED();

  long jr = lroundf(((RACK_LENGTH_MM / 2.0f) - RACK_MARGIN_MM) * STEPS_PER_MM);
  jogMin = -jr; jogMax = jr;
  recomputeKinematics();

  setupMotionTimer();
  xTaskCreatePinnedToCore(motionTask, "motion", 6144, NULL, 5, NULL, 0);

  gLoopBeat = millis();
  gEnabled = true;
  digitalWrite(EN_PIN, LOW);
  printCalibrationReport();
}

void loop() {
  uint32_t now = millis();
  gLoopBeat = now;

  processEncoder(now);
  processEncoderButton(now);
  if (paramsDirty) recomputeKinematics();
  saveSettingsIfNeeded(now);
  updateLEDs();
  updateDisplay(now);
  delay(2);
}
