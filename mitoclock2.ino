#include <Arduino.h>

// ============================================================================
// MITOCLOCK 2 — Firmware Autônomo de Combate Sumô (Arduino Uno / ATmega328P)
// ============================================================================
// Arquitetura não-bloqueante em tempo real:
//  - Radar HC-SR04 acionado por interrupção de hardware (PCINT0 no pino 8/PB0)
//  - Filtro de mediana (3 amostras) + recuperação automática de travamento
//  - Sensores de linha com histerese, filtro anti-ruído e estatísticas ao vivo
//  - Frenagem eletromagnética ativa na borda + fuga direcional + anti-quina
//  - Máquina de estados de combate: abertura, ataque com recuo e investida,
//    recuperação rápida em leque e patrulha em arco
//  - Console serial de bancada compilado apenas quando DEBUG_ATIVO == true
// ============================================================================

// ATENÇÃO: true só na bancada; SEMPRE false no combate!
#define DEBUG_ATIVO false
#define DEBUG_BAUD  9600

// ----------------------------------------------------------------------------
// Mapeamento de Pinos (100% compatível com o hardware L298N + HC-SR04 + Linha)
// ----------------------------------------------------------------------------
#define IN1        5   // Motor Esquerdo Ré (PWM)
#define IN2        3   // Motor Esquerdo Frente (PWM)
#define IN3        9   // Motor Direito Ré (PWM)
#define IN4        10  // Motor Direito Frente (PWM)

#define TRIG       7   // HC-SR04 Trigger
#define ECHO       8   // HC-SR04 Echo (ATmega328P PB0 / PCINT0)
#define LINHA_ESQ  A0  // Sensor de linha esquerdo
#define LINHA_DIR  A1  // Sensor de linha direito
#define LED_STATUS LED_BUILTIN

// ----------------------------------------------------------------------------
// Calibração dos Sensores de Linha (PRETO = alto | BRANCO = baixo)
// ----------------------------------------------------------------------------
const int     LIMITE_ESQ        = 360;
const int     LIMITE_DIR        = 192;
const int     HISTERESE_LINHA   = 25;   // Banda morta para evitar oscilação na borda
const uint8_t FILTRO_LINHA_HITS = 2;    // Leituras seguidas acima do limite para confirmar borda

// ----------------------------------------------------------------------------
// Parâmetros do Radar Ultrassônico (HC-SR04 via PCINT0)
// ----------------------------------------------------------------------------
const int           ALCANCE_CM         = 40;    // Ajuste para ~75% do diâmetro do ringue
const int           DIST_MIN_CM        = 2;     // Ignora ecos falsos abaixo de 2 cm
const int           DIST_IMPACTO_CM    = 12;    // Distância considerada contato/empurrão
const int           DIST_SEM_ALVO      = 999;   // Código de ausência de eco
const unsigned long RADAR_INTERVALO_MS = 28;    // Intervalo entre disparos (~35 Hz)
const unsigned long ECHO_TIMEOUT_US    = 4800;  // ~82 cm máx para manter radar ágil
const unsigned long ECHO_TRAVADO_MS    = 65;    // Tempo para destravar módulo HC-SR04 preso em HIGH

// ----------------------------------------------------------------------------
// Ajuste Fino de Motores (PWM 0..255 e trim para compensar desvios mecânicos)
// ----------------------------------------------------------------------------
const int VEL_ATAQUE       = 255;
const int VEL_GIRO_BUSCA   = 165;  // Devagar o bastante para não passar direto do alvo
const int VEL_ABERTURA     = 225;
const int VEL_PATRULHA_EXT = 195;
const int VEL_PATRULHA_INT = 120;
const int VEL_FUGA_RECUO   = 255;
const int VEL_FUGA_RECUO_SUAVE = 210;
const int VEL_FUGA_GIRO    = 230;
const int VEL_RECUO_IMPULSO = 200;  // Recuo curto e reto para ganhar embalo
const int TRIM_ESQ_PCT     = 100;  // Ajuste entre 70..100 se o robô puxar de lado
const int TRIM_DIR_PCT     = 100;

// ----------------------------------------------------------------------------
// Temporizações de Combate (todas em milissegundos, sem delay() no loop)
// ----------------------------------------------------------------------------
const unsigned long TEMPO_ESPERA_INICIAL_MS  = 2000;  // 2s de espera inicial
const unsigned long TEMPO_ABERTURA_MS        = 160;
const unsigned long TEMPO_FREIO_BORDA_MS     = 40;    // Frenagem ativa antes de reverter
const unsigned long TEMPO_RECUO_SIMPLES_MS   = 175;
const unsigned long TEMPO_RECUO_DUPLO_MS     = 230;
const unsigned long TEMPO_GIRO_SIMPLES_MS    = 200;
const unsigned long TEMPO_GIRO_DUPLO_MS      = 300;
const unsigned long TEMPO_GIRO_EVASIVO_MS    = 350;
const unsigned long TEMPO_GIRO_MIN_CANCEL_MS = 95;    // Tempo mínimo antes de cancelar giro para ataque
const unsigned long TRAVA_IMPACTO_MS         = 320;   // Segura empurrão se o eco falhar no choque
const unsigned long TRAVA_LONGE_MS           = 150;   // Memória curta do alvo à distância
const unsigned long TEMPO_RECUPERACAO_MS     = 220;   // Meio-ciclo da varredura estreita pós-perda
const unsigned long TEMPO_VARREDURA_MAX_MS   = 1400;  // Tempo girando antes de patrulhar em arco
const unsigned long TEMPO_PATRULHA_MS        = 350;   // Duração da patrulha em arco pelo dojô
const unsigned long TEMPO_TRAVADO_AVANCO_MS  = 700;   // Sem reduzir distância durante avanço
const unsigned long TEMPO_TRAVADO_CONTATO_MS = 900;   // Empurrão travado em contato próximo
const unsigned long TEMPO_RECUO_IMPULSO_MS   = 180;   // Andadinha curta para trás
const unsigned long TEMPO_RECUO_PAUSA_MS     = 35;    // Pausa breve na reversão (evita pico de corrente)
const int           MARGEM_PROGRESSO_CM      = 3;     // Queda mínima de distância que indica avanço real
const int           MARGEM_AFASTAMENTO_CM    = 6;     // Afastamento que reinicia referência de distância
const unsigned long JANELA_PANICO_MS         = 1200;  // Janela para detectar quina repetida

// ----------------------------------------------------------------------------
// Tipos e Estruturas (declarados antes das funções para evitar falhas de protótipo)
// ----------------------------------------------------------------------------
enum EstrategiaInicial : uint8_t {
  ESTRATEGIA_ATAQUE_DIRETO = 0,
  ESTRATEGIA_FLANCO_DIR,
  ESTRATEGIA_FLANCO_ESQ,
  ESTRATEGIA_ESPERA_DEFENSIVA,
  ESTRATEGIA_TOTAL
};

enum EstadoBot : uint8_t {
  ESTADO_ABERTURA = 0,
  ESTADO_BUSCA_VARREDURA,
  ESTADO_BUSCA_PATRULHA,
  ESTADO_RECUPERACAO_ALVO,
  ESTADO_ATAQUE,
  ESTADO_ATAQUE_RECUO,
  ESTADO_FUGA_FREIO,
  ESTADO_FUGA_RECUO,
  ESTADO_FUGA_GIRO,
  ESTADO_PAUSADO
};

struct SensorLinha {
  int     val;
  int     minVal;
  int     maxVal;
  uint8_t hits;
  bool    ativo;
};

// ----------------------------------------------------------------------------
// Variáveis da Interrupção do Radar (PCINT0 - Pino 8 / PB0)
// ----------------------------------------------------------------------------
volatile unsigned long echoInicioUs  = 0;
volatile unsigned long echoDuracaoUs = 0;
volatile bool          echoEmMedicao = false;
volatile bool          echoPronto    = false;

// ----------------------------------------------------------------------------
// Estado Global do Robô
// ----------------------------------------------------------------------------
EstrategiaInicial estrategiaAtual = ESTRATEGIA_ATAQUE_DIRETO;
EstadoBot         estado          = ESTADO_ABERTURA;
unsigned long     inicioEstadoMs  = 0;

SensorLinha linhaEsq = {0, 1023, 0, 0, false};
SensorLinha linhaDir = {0, 1023, 0, 0, false};

// Radar e travamento de alvo
int           histDist[3]    = {DIST_SEM_ALVO, DIST_SEM_ALVO, DIST_SEM_ALVO};
uint8_t       histIdx        = 0;
int           distBruta      = DIST_SEM_ALVO;
int           distFiltrada   = DIST_SEM_ALVO;
bool          alvoNoAlcance  = false;
bool          alvoPerto      = false;
bool          alvoTravado    = false;
bool          radarFalha     = false;
uint8_t       hitsAlvo       = 0;
unsigned long ultimoTrigMs   = 0;
unsigned long ultimoAlvoMs   = 0;
unsigned long travaAtualMs   = TRAVA_LONGE_MS;

// Controle tático de busca, fuga e anti-empate
bool          girarParaDireita   = true;
bool          patrulhaParaDir    = true;
bool          fugaEsqAtiva       = false;
bool          fugaDirAtiva       = false;
unsigned long recuoDuracaoMs     = TEMPO_RECUO_SIMPLES_MS;
unsigned long giroDuracaoMs      = TEMPO_GIRO_SIMPLES_MS;
unsigned long ultimaFugaMs       = 0;
uint8_t       contadorPanicoBorda = 0;

int           distRefAtaque        = DIST_SEM_ALVO;
unsigned long inicioSemProgressoMs = 0;

// Estatísticas e telemetria
unsigned long contCiclos       = 0;
unsigned long ultimoHzMs       = 0;
unsigned int  loopHz           = 0;
unsigned int  totalAlvos       = 0;
unsigned int  totalFugas       = 0;
unsigned int  totalFalhasRadar = 0;

#if DEBUG_ATIVO
unsigned long ultimoLogMs      = 0;
bool          testeMotorAtivo  = false;
unsigned long inicioTesteMs    = 0;
#endif

// ----------------------------------------------------------------------------
// ISR do HC-SR04 (Pin Change Interrupt no pino 8 = PB0 / PCINT0)
// ----------------------------------------------------------------------------
ISR(PCINT0_vect) {
  unsigned long agoraUs = micros();
  if (PINB & (1 << PB0)) {
    echoInicioUs  = agoraUs;
    echoEmMedicao = true;
  } else if (echoEmMedicao) {
    echoDuracaoUs = agoraUs - echoInicioUs;
    echoEmMedicao = false;
    echoPronto    = true;
  }
}

// ----------------------------------------------------------------------------
// Driver Diferencial de Motores & Frenagem Eletromagnética
// ----------------------------------------------------------------------------
int aplicarTrim(int vel, int trimPct) {
  long ajustada = ((long)vel * (long)trimPct) / 100L;
  if (ajustada > 255L)  return 255;
  if (ajustada < -255L) return -255;
  return (int)ajustada;
}

void acionarRoda(uint8_t pinRe, uint8_t pinFrente, int vel) {
  if (vel > 0) {
    analogWrite(pinRe, 0);
    analogWrite(pinFrente, vel);
  } else if (vel < 0) {
    analogWrite(pinRe, -vel);
    analogWrite(pinFrente, 0);
  } else {
    analogWrite(pinRe, 0);
    analogWrite(pinFrente, 0);
  }
}

void motores(int velEsq, int velDir) {
  acionarRoda(IN1, IN2, aplicarTrim(velEsq, TRIM_ESQ_PCT));
  acionarRoda(IN3, IN4, aplicarTrim(velDir, TRIM_DIR_PCT));
}

void freiar() {
  // Curto ativo na ponte H (L298N INx=HIGH) para matar inércia instantaneamente
  analogWrite(IN1, 255);
  analogWrite(IN2, 255);
  analogWrite(IN3, 255);
  analogWrite(IN4, 255);
}

void parar() {
  analogWrite(IN1, 0);
  analogWrite(IN2, 0);
  analogWrite(IN3, 0);
  analogWrite(IN4, 0);
}

// ----------------------------------------------------------------------------
// Subsistemas de Sensores (Linha com Histerese + Radar Não-Bloqueante)
// ----------------------------------------------------------------------------
void resetarCalibracaoLinha() {
  linhaEsq.minVal = 1023;
  linhaEsq.maxVal = 0;
  linhaDir.minVal = 1023;
  linhaDir.maxVal = 0;
}

void atualizarLinha(SensorLinha &s, uint8_t pino, int limite) {
  int leitura = analogRead(pino);
  s.val = leitura;

  if (leitura < s.minVal) s.minVal = leitura;
  if (leitura > s.maxVal) s.maxVal = leitura;

  if (leitura > limite) {
    if (s.hits < FILTRO_LINHA_HITS) s.hits++;
    if (s.hits >= FILTRO_LINHA_HITS) s.ativo = true;
  } else if (leitura < (limite - HISTERESE_LINHA)) {
    s.hits  = 0;
    s.ativo = false;
  }
}

int mediana3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

void configurarRadar() {
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);

  noInterrupts();
  echoEmMedicao = false;
  echoPronto    = false;
  PCICR  |= (1 << PCIE0);     // Habilita interrupção de grupo na Porta B
  PCMSK0  = (1 << PCINT0);    // Apenas bit 0 (pino 8); PWM nos pinos 9/10 não dispara ISR
  PCIFR  |= (1 << PCIF0);     // Limpa pendências anteriores
  interrupts();
}

void destravarRadar(unsigned long agoraMs) {
  // Alguns clones HC-SR04 travam ECHO em HIGH quando não recebem eco; pulso LOW recupera
  PCMSK0 &= ~(1 << PCINT0);
  noInterrupts();
  echoEmMedicao = false;
  echoPronto    = false;
  interrupts();

  pinMode(ECHO, OUTPUT);
  digitalWrite(ECHO, LOW);
  delay(2);
  pinMode(ECHO, INPUT);

  PCIFR  |= (1 << PCIF0);
  PCMSK0 |= (1 << PCINT0);

  radarFalha = true;
  totalFalhasRadar++;
  ultimoTrigMs = agoraMs;
}

void dispararTrig() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
}

void atualizarRadar(unsigned long agoraMs) {
  bool          pronto;
  bool          medindo;
  unsigned long duracaoCopy;
  unsigned long inicioCopy;

  noInterrupts();
  pronto      = echoPronto;
  medindo     = echoEmMedicao;
  duracaoCopy = echoDuracaoUs;
  inicioCopy  = echoInicioUs;
  if (pronto) echoPronto = false;
  interrupts();

  // 1. Recupera módulo HC-SR04 travado em nível alto
  if ((medindo || (PINB & (1 << PB0))) && (unsigned long)(agoraMs - ultimoTrigMs) >= ECHO_TRAVADO_MS) {
    destravarRadar(agoraMs);
    histDist[0] = histDist[1] = histDist[2] = DIST_SEM_ALVO;
    distBruta     = DIST_SEM_ALVO;
    distFiltrada  = DIST_SEM_ALVO;
    alvoNoAlcance = false;
    alvoPerto     = false;
    hitsAlvo      = 0;
    alvoTravado   = false;
    return;
  }

  // 2. Cancela espera se borda de descida foi perdida e o pino já voltou a LOW
  if (medindo && !(PINB & (1 << PB0)) && (unsigned long)(micros() - inicioCopy) > ECHO_TIMEOUT_US) {
    noInterrupts();
    echoEmMedicao = false;
    interrupts();
    medindo = false;
  }

  // 3. Processa nova leitura concluída pela interrupção
  if (pronto) {
    if (duracaoCopy >= (unsigned long)DIST_MIN_CM * 58UL && duracaoCopy <= ECHO_TIMEOUT_US) {
      distBruta  = (int)(duracaoCopy / 58UL);
      radarFalha = false;
    } else {
      distBruta = DIST_SEM_ALVO;
      if (duracaoCopy > ECHO_TIMEOUT_US) radarFalha = false;
    }

    histDist[histIdx] = distBruta;
    histIdx = (histIdx + 1) % 3;
    distFiltrada = mediana3(histDist[0], histDist[1], histDist[2]);

    alvoNoAlcance = (distFiltrada >= DIST_MIN_CM && distFiltrada <= ALCANCE_CM);
    alvoPerto     = (distFiltrada >= DIST_MIN_CM && distFiltrada <= DIST_IMPACTO_CM);

    if (alvoNoAlcance) {
      if (hitsAlvo < 2) hitsAlvo++;
      bool jaEmAtaque = (estado == ESTADO_ATAQUE || estado == ESTADO_ATAQUE_RECUO);
      if (jaEmAtaque || hitsAlvo >= 2) {
        if (!alvoTravado) totalAlvos++;
        alvoTravado  = true;
        ultimoAlvoMs = agoraMs;
        travaAtualMs = alvoPerto ? TRAVA_IMPACTO_MS : TRAVA_LONGE_MS;
      }
    } else {
      hitsAlvo = 0;
    }
  }

  // 4. Expira memória do alvo quando ultrapassa a trava de impacto/alcance
  if (alvoTravado && !alvoNoAlcance) {
    if ((unsigned long)(agoraMs - ultimoAlvoMs) > travaAtualMs) {
      alvoTravado = false;
    }
  }

  // 5. Agenda próximo pulso de disparo sem bloquear o loop
  if (!medindo && !(PINB & (1 << PB0)) && (unsigned long)(agoraMs - ultimoTrigMs) >= RADAR_INTERVALO_MS) {
    ultimoTrigMs = agoraMs;
    dispararTrig();
  }
}

// ----------------------------------------------------------------------------
// Transições da Máquina de Estados de Combate
// ----------------------------------------------------------------------------
void mudarEstado(EstadoBot novoEstado, unsigned long agoraMs) {
  estado         = novoEstado;
  inicioEstadoMs = agoraMs;
  if (novoEstado == ESTADO_ATAQUE) {
    distRefAtaque        = DIST_SEM_ALVO;
    inicioSemProgressoMs = agoraMs;
  }
}

void iniciarFuga(bool esq, bool dir, unsigned long agoraMs) {
  totalFugas++;
  alvoTravado = false;
  hitsAlvo    = 0;

  if (ultimaFugaMs != 0 && (unsigned long)(agoraMs - ultimaFugaMs) <= JANELA_PANICO_MS) {
    if (contadorPanicoBorda < 5) contadorPanicoBorda++;
  } else {
    contadorPanicoBorda = 0;
  }
  ultimaFugaMs = agoraMs;

  fugaEsqAtiva = esq;
  fugaDirAtiva = dir;

  if (esq && dir) {
    recuoDuracaoMs   = TEMPO_RECUO_DUPLO_MS;
    giroDuracaoMs    = TEMPO_GIRO_DUPLO_MS;
    girarParaDireita = !girarParaDireita; // Alterna em colisão frontal para evitar loops
  } else if (esq) {
    recuoDuracaoMs   = TEMPO_RECUO_SIMPLES_MS;
    giroDuracaoMs    = TEMPO_GIRO_SIMPLES_MS;
    girarParaDireita = true;
  } else {
    recuoDuracaoMs   = TEMPO_RECUO_SIMPLES_MS;
    giroDuracaoMs    = TEMPO_GIRO_SIMPLES_MS;
    girarParaDireita = false;
  }

  // Manobra evasiva ampliada se preso em quina repetidamente
  if (contadorPanicoBorda >= 2) {
    recuoDuracaoMs = TEMPO_RECUO_DUPLO_MS + 40;
    giroDuracaoMs  = TEMPO_GIRO_EVASIVO_MS;
  }

  freiar();
  mudarEstado(ESTADO_FUGA_FREIO, agoraMs);
}

// ----------------------------------------------------------------------------
// Indicador Visual de Status (LED_BUILTIN)
// ----------------------------------------------------------------------------
void atualizarLed(unsigned long agoraMs) {
  if (radarFalha) {
    // Pisca duplo rápido indicando falha recuperável no módulo ultrassônico
    unsigned long fase = agoraMs % 600;
    digitalWrite(LED_STATUS, (fase < 80 || (fase >= 160 && fase < 240)) ? HIGH : LOW);
    return;
  }

  switch (estado) {
    case ESTADO_ATAQUE:
    case ESTADO_ATAQUE_RECUO:
      digitalWrite(LED_STATUS, HIGH);
      break;
    case ESTADO_FUGA_FREIO:
    case ESTADO_FUGA_RECUO:
    case ESTADO_FUGA_GIRO:
      digitalWrite(LED_STATUS, ((agoraMs / 55) % 2) == 0 ? HIGH : LOW);
      break;
    case ESTADO_PAUSADO:
      digitalWrite(LED_STATUS, ((agoraMs / 500) % 2) == 0 ? HIGH : LOW);
      break;
    default:
      digitalWrite(LED_STATUS, (agoraMs % 400) < 90 ? HIGH : LOW);
      break;
  }
}

// ----------------------------------------------------------------------------
// Console Serial de Bancada (removido por completo quando DEBUG_ATIVO == false)
// ----------------------------------------------------------------------------
#if DEBUG_ATIVO
const __FlashStringHelper* nomeEstado(EstadoBot e) {
  switch (e) {
    case ESTADO_ABERTURA:         return F("ABERTURA");
    case ESTADO_BUSCA_VARREDURA:  return F("VARREDURA");
    case ESTADO_BUSCA_PATRULHA:   return F("PATRULHA");
    case ESTADO_RECUPERACAO_ALVO: return F("RECUPERA");
    case ESTADO_ATAQUE:           return F("ATAQUE");
    case ESTADO_ATAQUE_RECUO:     return F("RECUO_ATK");
    case ESTADO_FUGA_FREIO:       return F("FUGA_FREIO");
    case ESTADO_FUGA_RECUO:       return F("FUGA_RECUO");
    case ESTADO_FUGA_GIRO:        return F("FUGA_GIRO");
    case ESTADO_PAUSADO:          return F("PAUSADO");
    default:                      return F("?");
  }
}

const __FlashStringHelper* nomeEstrategia(EstrategiaInicial est) {
  switch (est) {
    case ESTRATEGIA_ATAQUE_DIRETO:    return F("ATAQUE_DIRETO");
    case ESTRATEGIA_FLANCO_DIR:       return F("FLANCO_DIR");
    case ESTRATEGIA_FLANCO_ESQ:       return F("FLANCO_ESQ");
    case ESTRATEGIA_ESPERA_DEFENSIVA: return F("ESPERA_DEF");
    default:                          return F("?");
  }
}

void imprimirAjudaSerial() {
  Serial.println(F("Cmds: [p]ausa [c]alibracao [r]eset [t]este-motor [s]tats/estrategia [h]elp"));
}

void processarSerial(unsigned long agoraMs, bool duranteEspera) {
  while (Serial.available() > 0) {
    char cmd = (char)Serial.read();
    switch (cmd) {
      case 'p':
      case 'P':
        if (estado == ESTADO_PAUSADO) {
          testeMotorAtivo = false;
          mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
          Serial.println(F("[PAUSA] OFF -> combate"));
        } else {
          testeMotorAtivo = false;
          parar();
          mudarEstado(ESTADO_PAUSADO, agoraMs);
          Serial.println(F("[PAUSA] ON"));
        }
        break;

      case 'c':
      case 'C': {
        int sugEsq = (linhaEsq.minVal + linhaEsq.maxVal) / 2;
        int sugDir = (linhaDir.minVal + linhaDir.maxVal) / 2;
        Serial.print(F("[CAL] E:")); Serial.print(linhaEsq.val);
        Serial.print(F(" (")); Serial.print(linhaEsq.minVal);
        Serial.print(F("..")); Serial.print(linhaEsq.maxVal);
        Serial.print(F(" lim=")); Serial.print(LIMITE_ESQ);
        Serial.print(F(" sug=")); Serial.print(sugEsq);
        Serial.print(F(") | D:")); Serial.print(linhaDir.val);
        Serial.print(F(" (")); Serial.print(linhaDir.minVal);
        Serial.print(F("..")); Serial.print(linhaDir.maxVal);
        Serial.print(F(" lim=")); Serial.print(LIMITE_DIR);
        Serial.print(F(" sug=")); Serial.print(sugDir);
        Serial.println(F(")"));
        break;
      }

      case 'r':
      case 'R':
        resetarCalibracaoLinha();
        Serial.println(F("[CAL] min/max zerados"));
        break;

      case 't':
      case 'T':
        if (duranteEspera || estado != ESTADO_PAUSADO) {
          Serial.println(F("[TESTE] Pause antes com 'p'"));
        } else {
          testeMotorAtivo = true;
          inicioTesteMs   = agoraMs;
          Serial.println(F("[TESTE] Pulso E->D"));
        }
        break;

      case 's':
      case 'S':
        if (duranteEspera || estado == ESTADO_PAUSADO) {
          estrategiaAtual = (EstrategiaInicial)((estrategiaAtual + 1) % ESTRATEGIA_TOTAL);
        }
        Serial.print(F("[STATS] Hz:")); Serial.print(loopHz);
        Serial.print(F(" Alvos:")); Serial.print(totalAlvos);
        Serial.print(F(" Fugas:")); Serial.print(totalFugas);
        Serial.print(F(" FalhaRadar:")); Serial.print(totalFalhasRadar);
        Serial.print(F(" Est:")); Serial.println(nomeEstrategia(estrategiaAtual));
        break;

      case 'h':
      case 'H':
        imprimirAjudaSerial();
        break;

      default:
        break;
    }
  }
}

void atualizarTelemetria(unsigned long agoraMs) {
  if ((unsigned long)(agoraMs - ultimoLogMs) < 120) return;
  ultimoLogMs = agoraMs;

  Serial.print(F("E:")); Serial.print(linhaEsq.val);
  Serial.print(F(" D:")); Serial.print(linhaDir.val);
  Serial.print(F(" R:")); Serial.print(distFiltrada);
  Serial.print(F(" ")); Serial.println(nomeEstado(estado));
}
#endif

// ----------------------------------------------------------------------------
// Inicialização e Contagem Regressiva de 2 Segundos
// ----------------------------------------------------------------------------
void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LED_STATUS, OUTPUT);

  parar();
  configurarRadar();
  resetarCalibracaoLinha();

#if DEBUG_ATIVO
  Serial.begin(DEBUG_BAUD);
  Serial.println(F("=== MITOCLOCK 2 READY ==="));
  imprimirAjudaSerial();
#endif

  // Contagem regressiva não-bloqueante com batimento acelerado no LED
  unsigned long inicioEspera = millis();
  while ((unsigned long)(millis() - inicioEspera) < TEMPO_ESPERA_INICIAL_MS) {
    unsigned long agoraMs   = millis();
    unsigned long decorrido = agoraMs - inicioEspera;

    unsigned long periodoBlink = 400;
    if (decorrido > (TEMPO_ESPERA_INICIAL_MS * 4UL) / 5UL)       periodoBlink = 65;
    else if (decorrido > (TEMPO_ESPERA_INICIAL_MS * 3UL) / 5UL)  periodoBlink = 125;
    else if (decorrido > (TEMPO_ESPERA_INICIAL_MS * 3UL) / 10UL) periodoBlink = 250;

    digitalWrite(LED_STATUS, ((decorrido / periodoBlink) % 2) == 0 ? HIGH : LOW);

    atualizarLinha(linhaEsq, LINHA_ESQ, LIMITE_ESQ);
    atualizarLinha(linhaDir, LINHA_DIR, LIMITE_DIR);
    atualizarRadar(agoraMs);

#if DEBUG_ATIVO
    processarSerial(agoraMs, true);
    if (estado == ESTADO_PAUSADO) break;
#endif
  }

  unsigned long agoraMs = millis();
  ultimoHzMs = agoraMs;
  if (estado != ESTADO_PAUSADO) {
    mudarEstado(ESTADO_ABERTURA, agoraMs);
  }
}

// ----------------------------------------------------------------------------
// Loop Principal em Tempo Real (sem nenhum delay bloqueante)
// ----------------------------------------------------------------------------
void loop() {
  unsigned long agoraMs = millis();

  // Medição da frequência do loop (Hz)
  contCiclos++;
  if ((unsigned long)(agoraMs - ultimoHzMs) >= 1000) {
    loopHz     = (unsigned int)contCiclos;
    contCiclos = 0;
    ultimoHzMs = agoraMs;
  }

#if DEBUG_ATIVO
  processarSerial(agoraMs, false);
#endif

  // Leitura contínua dos sensores em cada passagem do loop
  atualizarLinha(linhaEsq, LINHA_ESQ, LIMITE_ESQ);
  atualizarLinha(linhaDir, LINHA_DIR, LIMITE_DIR);
  atualizarRadar(agoraMs);

  // Modo pausado de bancada (com suporte a pulso de teste seguro)
  if (estado == ESTADO_PAUSADO) {
#if DEBUG_ATIVO
    if (testeMotorAtivo) {
      unsigned long dtTeste = agoraMs - inicioTesteMs;
      if (dtTeste < 250) {
        motores(140, 0);
      } else if (dtTeste < 500) {
        motores(0, 140);
      } else {
        parar();
        testeMotorAtivo = false;
        Serial.println(F("[TESTE] OK"));
      }
    } else {
      parar();
    }
    atualizarTelemetria(agoraMs);
#else
    parar();
#endif
    atualizarLed(agoraMs);
    return;
  }

  // --------------------------------------------------------------------------
  // 1. PRIORIDADE ABSOLUTA: fuga direcional da borda preta
  //    Ativa inclusive durante abertura, ataque e giro de fuga!
  // --------------------------------------------------------------------------
  if ((linhaEsq.ativo || linhaDir.ativo) &&
      estado != ESTADO_FUGA_FREIO &&
      estado != ESTADO_FUGA_RECUO) {
    iniciarFuga(linhaEsq.ativo, linhaDir.ativo, agoraMs);
  }

  // --------------------------------------------------------------------------
  // 2. EXECUÇÃO DA MÁQUINA DE ESTADOS DE COMBATE
  // --------------------------------------------------------------------------
  unsigned long tempoNoEstado = agoraMs - inicioEstadoMs;

  switch (estado) {
    case ESTADO_FUGA_FREIO:
      freiar();
      if (tempoNoEstado >= TEMPO_FREIO_BORDA_MS) {
        mudarEstado(ESTADO_FUGA_RECUO, agoraMs);
      }
      break;

    case ESTADO_FUGA_RECUO:
      if (fugaEsqAtiva && !fugaDirAtiva) {
        motores(-VEL_FUGA_RECUO, -VEL_FUGA_RECUO_SUAVE);
      } else if (fugaDirAtiva && !fugaEsqAtiva) {
        motores(-VEL_FUGA_RECUO_SUAVE, -VEL_FUGA_RECUO);
      } else {
        motores(-VEL_FUGA_RECUO, -VEL_FUGA_RECUO);
      }
      if (tempoNoEstado >= recuoDuracaoMs) {
        mudarEstado(ESTADO_FUGA_GIRO, agoraMs);
      }
      break;

    case ESTADO_FUGA_GIRO:
      if (girarParaDireita) motores(VEL_FUGA_GIRO, -VEL_FUGA_GIRO);
      else                  motores(-VEL_FUGA_GIRO, VEL_FUGA_GIRO);

      if (alvoTravado && tempoNoEstado >= TEMPO_GIRO_MIN_CANCEL_MS) {
        mudarEstado(ESTADO_ATAQUE, agoraMs);
      } else if (tempoNoEstado >= giroDuracaoMs) {
        mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
      }
      break;

    case ESTADO_ABERTURA:
      if (alvoTravado) {
        mudarEstado(ESTADO_ATAQUE, agoraMs);
        break;
      }

      if (estrategiaAtual == ESTRATEGIA_ATAQUE_DIRETO) {
        motores(VEL_ABERTURA, VEL_ABERTURA);
        if (tempoNoEstado >= TEMPO_ABERTURA_MS) {
          mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
        }
      } else if (estrategiaAtual == ESTRATEGIA_FLANCO_DIR) {
        motores(VEL_ABERTURA, VEL_PATRULHA_INT);
        girarParaDireita = false;
        if (tempoNoEstado >= TEMPO_ABERTURA_MS + 80) {
          mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
        }
      } else if (estrategiaAtual == ESTRATEGIA_FLANCO_ESQ) {
        motores(VEL_PATRULHA_INT, VEL_ABERTURA);
        girarParaDireita = true;
        if (tempoNoEstado >= TEMPO_ABERTURA_MS + 80) {
          mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
        }
      } else {
        parar();
        if (tempoNoEstado >= TEMPO_ABERTURA_MS) {
          mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
        }
      }
      break;

    case ESTADO_ATAQUE:
      if (!alvoTravado) {
        mudarEstado(ESTADO_RECUPERACAO_ALVO, agoraMs);
        break;
      }

      motores(VEL_ATAQUE, VEL_ATAQUE);

      if (alvoNoAlcance) {
        if (distRefAtaque == DIST_SEM_ALVO ||
            distFiltrada <= (distRefAtaque - MARGEM_PROGRESSO_CM) ||
            distFiltrada >= (distRefAtaque + MARGEM_AFASTAMENTO_CM)) {
          distRefAtaque        = distFiltrada;
          inicioSemProgressoMs = agoraMs;
        } else {
          unsigned long limiteTravadoMs = alvoPerto ? TEMPO_TRAVADO_CONTATO_MS : TEMPO_TRAVADO_AVANCO_MS;
          if ((unsigned long)(agoraMs - inicioSemProgressoMs) >= limiteTravadoMs) {
            mudarEstado(ESTADO_ATAQUE_RECUO, agoraMs);
          }
        }
      }
      break;

    case ESTADO_ATAQUE_RECUO:
      // Pausa breve -> andadinha reta para trás -> pausa breve -> investida no mesmo alvo
      if (tempoNoEstado < TEMPO_RECUO_PAUSA_MS) {
        parar();
      } else if (tempoNoEstado < (TEMPO_RECUO_PAUSA_MS + TEMPO_RECUO_IMPULSO_MS)) {
        motores(-VEL_RECUO_IMPULSO, -VEL_RECUO_IMPULSO);
      } else if (tempoNoEstado < (TEMPO_RECUO_PAUSA_MS * 2UL + TEMPO_RECUO_IMPULSO_MS)) {
        parar();
      } else {
        alvoTravado  = true;
        ultimoAlvoMs = agoraMs;
        travaAtualMs = TRAVA_IMPACTO_MS;
        mudarEstado(ESTADO_ATAQUE, agoraMs);
      }
      break;

    case ESTADO_RECUPERACAO_ALVO:
      if (alvoTravado) {
        mudarEstado(ESTADO_ATAQUE, agoraMs);
        break;
      }

      // Varredura rápida oscilante antes de voltar à busca completa
      if (tempoNoEstado < TEMPO_RECUPERACAO_MS) {
        int velRec = VEL_GIRO_BUSCA + 20;
        if (girarParaDireita) motores(velRec, -velRec);
        else                  motores(-velRec, velRec);
      } else if (tempoNoEstado < (TEMPO_RECUPERACAO_MS * 2)) {
        int velRec = VEL_GIRO_BUSCA + 20;
        if (girarParaDireita) motores(-velRec, velRec);
        else                  motores(velRec, -velRec);
      } else {
        girarParaDireita = !girarParaDireita;
        mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
      }
      break;

    case ESTADO_BUSCA_VARREDURA:
      if (alvoTravado) {
        mudarEstado(ESTADO_ATAQUE, agoraMs);
        break;
      }

      if (girarParaDireita) motores(VEL_GIRO_BUSCA, -VEL_GIRO_BUSCA);
      else                  motores(-VEL_GIRO_BUSCA, VEL_GIRO_BUSCA);

      if (tempoNoEstado >= TEMPO_VARREDURA_MAX_MS) {
        patrulhaParaDir = !patrulhaParaDir;
        mudarEstado(ESTADO_BUSCA_PATRULHA, agoraMs);
      }
      break;

    case ESTADO_BUSCA_PATRULHA:
      if (alvoTravado) {
        mudarEstado(ESTADO_ATAQUE, agoraMs);
        break;
      }

      if (patrulhaParaDir) motores(VEL_PATRULHA_EXT, VEL_PATRULHA_INT);
      else                 motores(VEL_PATRULHA_INT, VEL_PATRULHA_EXT);

      if (tempoNoEstado >= TEMPO_PATRULHA_MS) {
        mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
      }
      break;

    default:
      parar();
      mudarEstado(ESTADO_BUSCA_VARREDURA, agoraMs);
      break;
  }

  atualizarLed(agoraMs);

#if DEBUG_ATIVO
  atualizarTelemetria(agoraMs);
#endif
}
