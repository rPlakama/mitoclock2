// ===== PINAGEM DO SEU ROBÔ =====
#define MOTOR_ESQ_F 2   // IN1 (sem PWM -> HIGH/LOW)
#define MOTOR_ESQ_T 3   // IN2 (PWM ~) -> frente esquerdo
#define MOTOR_DIR_F 4   // IN3 (sem PWM -> HIGH/LOW)
#define MOTOR_DIR_T 5   // IN4 (PWM ~) -> frente direito

#define TRIG 7          // HC-SR04 TRIG
#define ECHO 8          // HC-SR04 ECHO

#define LINHA_ESQ A0    // Sensor de linha esquerdo (AO)
#define LINHA_DIR A1    // Sensor de linha direito (AO)

// ===== CONTROLE DE TESTE / COMBATE =====
const bool DEBUG_SERIAL  = true;  // imprime sensores e estado no USB (9600 baud)
const bool LIGAR_MOTORES = true;  // mude para false pra testar na mesa sem andar
const bool BORDA_CLARA   = true;  // true = ringue preto / borda branca | false = invertido

// ===== CALIBRAÇÃO E COMBATE =====
const int LIMITE_LINHA_ESQ = 300;  // claro ~28, escuro ~600
const int LIMITE_LINHA_DIR = 160;  // claro ~70, escuro ~200-470
const int LIMITE_DISTANCIA = 45;   // cm para travar mira e atacar

const int VEL_ATAQUE       = 255;
const int VEL_PROCURA      = 210;
const int VEL_AVANCO_BUSCA = 190;

// ===== TEMPOS (ms) =====
const unsigned long TEMPO_INICIO       = 5000; // 5s oficial (use 2000 em teste)
const unsigned long TEMPO_FREIO        = 50;
const unsigned long TEMPO_RE           = 280;
const unsigned long TEMPO_GIRO_FUGA    = 280;
const unsigned long TEMPO_GIRO_180     = 420;
const unsigned long INTERVALO_PING     = 25;
const unsigned long INTERVALO_DEBUG    = 150;  // evita encher o buffer Serial
const unsigned long TEMPO_MEMORIA_ALVO = 150;
const unsigned long TEMPO_GIRO_BUSCA   = 1500;
const unsigned long TEMPO_AVANCO_BUSCA = 300;

// ===== VARIÁVEIS DE ESTADO =====
unsigned long ultimoPing      = 0;
unsigned long ultimoDebug     = 0;
unsigned long ultimoAlvoVisto = 0;
unsigned long inicioBusca     = 0;

int distanciaAtual = 999;
bool alvoTravado   = false;
bool buscarDireita = false;

// ===== SENSORES =====
bool viuLinha(int leitura, int limite) {
  return BORDA_CLARA ? (leitura < limite) : (leitura > limite);
}

int medirDistancia() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long duracao = pulseIn(ECHO, HIGH, 6000);
  if (duracao == 0) {
    return 999;
  }
  return (int)(duracao / 58);
}

// ===== MOTORES (_T = frente com PWM | _F = ré digital HIGH/LOW) =====
void frente(int vel) {
  if (!LIGAR_MOTORES) return;
  digitalWrite(MOTOR_ESQ_F, LOW);
  digitalWrite(MOTOR_DIR_F, LOW);
  analogWrite(MOTOR_ESQ_T, vel);
  analogWrite(MOTOR_DIR_T, vel);
}

void tras() {
  if (!LIGAR_MOTORES) return;
  analogWrite(MOTOR_ESQ_T, 0);
  analogWrite(MOTOR_DIR_T, 0);
  digitalWrite(MOTOR_ESQ_F, HIGH);
  digitalWrite(MOTOR_DIR_F, HIGH);
}

void esquerda(int vel) {
  if (!LIGAR_MOTORES) return;
  digitalWrite(MOTOR_ESQ_F, HIGH);
  analogWrite(MOTOR_ESQ_T, 0);
  digitalWrite(MOTOR_DIR_F, LOW);
  analogWrite(MOTOR_DIR_T, vel);
}

void direita(int vel) {
  if (!LIGAR_MOTORES) return;
  digitalWrite(MOTOR_ESQ_F, LOW);
  analogWrite(MOTOR_ESQ_T, vel);
  digitalWrite(MOTOR_DIR_F, HIGH);
  analogWrite(MOTOR_DIR_T, 0);
}

void frear() {
  if (!LIGAR_MOTORES) return;
  digitalWrite(MOTOR_ESQ_F, HIGH);
  digitalWrite(MOTOR_DIR_F, HIGH);
  analogWrite(MOTOR_ESQ_T, 255);
  analogWrite(MOTOR_DIR_T, 255);
}

void parar() {
  digitalWrite(MOTOR_ESQ_F, LOW);
  digitalWrite(MOTOR_DIR_F, LOW);
  analogWrite(MOTOR_ESQ_T, 0);
  analogWrite(MOTOR_DIR_T, 0);
}

// ===== LOG SERIAL COMPACTO =====
void logStatus(int esq, int dir, int dist, const char* estado) {
  if (!DEBUG_SERIAL) return;
  Serial.print(F("E:"));
  Serial.print(esq);
  Serial.print(F(" D:"));
  Serial.print(dir);
  Serial.print(F(" | Dist:"));
  Serial.print(dist);
  Serial.print(F(" | ["));
  Serial.print(estado);
  Serial.println(F("]"));
}

// ===== MANOBRA DE FUGA DA BORDA =====
void fugirDaLinha(bool esq, bool dir, int valEsq, int valDir) {
  alvoTravado = false;

  const char* motivo = (esq && dir) ? "FUGA_180" : (esq ? "FUGA_ESQ" : "FUGA_DIR");
  logStatus(valEsq, valDir, distanciaAtual, motivo);

  frear();
  delay(TEMPO_FREIO);
  tras();
  delay(TEMPO_RE);

  unsigned long tempoGiro;
  if (esq && dir) {
    tempoGiro = TEMPO_GIRO_180;
    buscarDireita = true;
    direita(VEL_PROCURA);
  } else if (esq) {
    tempoGiro = TEMPO_GIRO_FUGA;
    buscarDireita = true;
    direita(VEL_PROCURA);
  } else {
    tempoGiro = TEMPO_GIRO_FUGA;
    buscarDireita = false;
    esquerda(VEL_PROCURA);
  }

  unsigned long inicioGiro = millis();
  unsigned long pingGiro = 0;

  while (millis() - inicioGiro < tempoGiro) {
    if (viuLinha(analogRead(LINHA_ESQ), LIMITE_LINHA_ESQ) ||
        viuLinha(analogRead(LINHA_DIR), LIMITE_LINHA_DIR)) {
      break;
    }

    if (millis() - inicioGiro > 120 && millis() - pingGiro >= INTERVALO_PING) {
      pingGiro = millis();
      int d = medirDistancia();
      distanciaAtual = d;
      if (d > 0 && d <= LIMITE_DISTANCIA) {
        alvoTravado = true;
        ultimoAlvoVisto = millis();
        if (DEBUG_SERIAL) Serial.println(F(">> CONTRA-ATAQUE NO GIRO!"));
        break;
      }
    }
  }

  inicioBusca = millis();
}

// ===== SETUP =====
void setup() {
  if (DEBUG_SERIAL) {
    Serial.begin(9600);
    Serial.println(F("=== SUMO INICIANDO (AGUARDANDO CONTAGEM) ==="));
  }

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  pinMode(LINHA_ESQ, INPUT);
  pinMode(LINHA_DIR, INPUT);

  pinMode(MOTOR_ESQ_F, OUTPUT);
  pinMode(MOTOR_ESQ_T, OUTPUT);
  pinMode(MOTOR_DIR_F, OUTPUT);
  pinMode(MOTOR_DIR_T, OUTPUT);

  parar();
  delay(TEMPO_INICIO);

  if (DEBUG_SERIAL) Serial.println(F("=== COMBATE LIBERADO ==="));
  inicioBusca = millis();
}

// ===== LOOP DE COMBATE =====
void loop() {
  // 1. PRIORIDADE TOTAL: Sensores de linha
  int valEsq = analogRead(LINHA_ESQ);
  int valDir = analogRead(LINHA_DIR);

  bool esq = viuLinha(valEsq, LIMITE_LINHA_ESQ);
  bool dir = viuLinha(valDir, LIMITE_LINHA_DIR);

  if (esq || dir) {
    fugirDaLinha(esq, dir, valEsq, valDir);
    return;
  }

  // 2. RADAR ULTRASSÔNICO NÃO-BLOQUEANTE
  if (millis() - ultimoPing >= INTERVALO_PING) {
    ultimoPing = millis();
    distanciaAtual = medirDistancia();

    if (distanciaAtual > 0 && distanciaAtual <= LIMITE_DISTANCIA) {
      alvoTravado = true;
      ultimoAlvoVisto = millis();
      inicioBusca = millis();
    } else if (millis() - ultimoAlvoVisto > TEMPO_MEMORIA_ALVO) {
      alvoTravado = false;
    }
  }

  // 3. ATAQUE OU BUSCA ATIVA
  const char* estadoAtual;

  if (alvoTravado) {
    estadoAtual = "ATAQUE";
    frente(VEL_ATAQUE);
  } else {
    unsigned long tempoSemAlvo = millis() - inicioBusca;

    if (tempoSemAlvo < TEMPO_GIRO_BUSCA) {
      if (buscarDireita) {
        estadoAtual = "BUSCA_DIR";
        direita(VEL_PROCURA);
      } else {
        estadoAtual = "BUSCA_ESQ";
        esquerda(VEL_PROCURA);
      }
    } else if (tempoSemAlvo < TEMPO_GIRO_BUSCA + TEMPO_AVANCO_BUSCA) {
      estadoAtual = "AVANCO";
      frente(VEL_AVANCO_BUSCA);
    } else {
      buscarDireita = !buscarDireita;
      inicioBusca = millis();
      estadoAtual = buscarDireita ? "BUSCA_DIR" : "BUSCA_ESQ";
    }
  }

  // 4. DEBUG PERIÓDICO (150ms -> sem engasgar o loop)
  if (DEBUG_SERIAL && (millis() - ultimoDebug >= INTERVALO_DEBUG)) {
    ultimoDebug = millis();
    logStatus(valEsq, valDir, distanciaAtual, estadoAtual);
  }
}
