// Pinos dos motores (L298N)
#define IN1 5   // Esquerdo Ré
#define IN2 3   // Esquerdo Frente
#define IN3 9   // Direito Ré
#define IN4 10  // Direito Frente

// Pinos dos sensores
#define TRIG 7
#define ECHO 8
#define LINHA_ESQ A0
#define LINHA_DIR A1

// Limiares calibrados (escuro/preto = valor alto | claro/branco = valor baixo)
const int LIMITE_ESQ = 300;
const int LIMITE_DIR = 160;
const int ALCANCE_CM = 45;

const bool DEBUG = true; // mude pra false no combate pra deixar o loop mais rápido

void avancar() {
  analogWrite(IN1, 0);   analogWrite(IN2, 255);
  analogWrite(IN3, 0);   analogWrite(IN4, 255);
}

void recuar() {
  analogWrite(IN1, 255); analogWrite(IN2, 0);
  analogWrite(IN3, 255); analogWrite(IN4, 0);
}

void girar() {
  analogWrite(IN1, 0);   analogWrite(IN2, 220);
  analogWrite(IN3, 220); analogWrite(IN4, 0);
}

void parar() {
  analogWrite(IN1, 0);   analogWrite(IN2, 0);
  analogWrite(IN3, 0);   analogWrite(IN4, 0);
}

int lerDistancia() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long duracao = pulseIn(ECHO, HIGH, 10000);
  if (duracao == 0) return 999;
  return duracao / 58;
}

void logar(int valEsq, bool esqPreto, int valDir, bool dirPreto, int dist, const char* acao) {
  if (!DEBUG) return;

  Serial.print(F("E:"));
  Serial.print(valEsq);
  Serial.print(esqPreto ? F("(PRETO) ") : F("(BRANCO) "));

  Serial.print(F("D:"));
  Serial.print(valDir);
  Serial.print(dirPreto ? F("(PRETO) ") : F("(BRANCO) "));

  Serial.print(F("| Dist:"));
  Serial.print(dist);
  Serial.print(F("cm | ["));
  Serial.print(acao);
  Serial.println(F("]"));
}

void setup() {
  if (DEBUG) Serial.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  parar();
  delay(2000); // espera 2s ao ligar (mude pra 5000 na regra oficial)
}

void loop() {
  int valEsq = analogRead(LINHA_ESQ);
  int valDir = analogRead(LINHA_DIR);

  bool esqPreto = valEsq > LIMITE_ESQ;
  bool dirPreto = valDir > LIMITE_DIR;

  // 1. Viu linha PRETA? Recua na hora e loga
  if (esqPreto || dirPreto) {
    recuar();
    logar(valEsq, esqPreto, valDir, dirPreto, lerDistancia(), "RECUAR");
    delay(350);
    return;
  }

  // 2. Viu objeto na frente? Ataca! Senão gira procurando
  int dist = lerDistancia();

  if (dist <= ALCANCE_CM) {
    avancar();
    logar(valEsq, esqPreto, valDir, dirPreto, dist, "ATAQUE");
  } else {
    girar(); // troque por parar(); se quiser parado sem alvo
    logar(valEsq, esqPreto, valDir, dirPreto, dist, "BUSCA");
  }

  delay(20);
}
