// Use pinos com PWM (~): 3, 5, 6, 9, 10 ou 11
#define MOTOR_ESQ_F 3   // Sentido FRENTE do par esquerdo (IN1)
#define MOTOR_ESQ_T 5   // Sentido TRÁS   do par esquerdo (IN2)
#define MOTOR_DIR_F 6   // Sentido FRENTE do par direito  (IN3)
#define MOTOR_DIR_T 10  // Sentido TRÁS   do par direito  (IN4)

const int VELOCIDADE = 100; // 64 costuma ser fraco demais para partir

void frente() {
  // Se AMBAS as esquerdas forem para trás, inverta 0 e VELOCIDADE nestas 2 linhas:
  analogWrite(MOTOR_ESQ_F, 0);
  analogWrite(MOTOR_ESQ_T, VELOCIDADE);

  // Se AMBAS as direitas forem para trás, inverta 0 e VELOCIDADE nestas 2 linhas:
  analogWrite(MOTOR_DIR_F, 0);
  analogWrite(MOTOR_DIR_T, VELOCIDADE);
}

void parar() {
  analogWrite(MOTOR_ESQ_F, 0);
  analogWrite(MOTOR_ESQ_T, 0);
  analogWrite(MOTOR_DIR_F, 0);
  analogWrite(MOTOR_DIR_T, 0);
}

void setup() {
  pinMode(MOTOR_ESQ_F, OUTPUT);
  pinMode(MOTOR_ESQ_T, OUTPUT);
  pinMode(MOTOR_DIR_F, OUTPUT);
  pinMode(MOTOR_DIR_T, OUTPUT);

  parar();
  delay(2000);
}

void loop() {
  frente();
}
