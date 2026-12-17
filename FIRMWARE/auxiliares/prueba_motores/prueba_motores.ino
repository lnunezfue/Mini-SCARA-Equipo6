/*
  MINI SCARA · PRUEBA MOTOR POR MOTOR (sola, despacio)
  Al prender o con RESET prueba uno por uno: J1, J2, Z, muñeca 360°, pinza.
  Antes de cada motor el LED parpadea N veces (1=J1 2=J2 3=Z 4=muñeca 5=pinza).
  En el Monitor serie dice qué motor se mueve y a qué ángulo. Al final se repite.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// canales del PCA
const int CH_J1 = 0, CH_J2 = 1, CH_Z = 2, CH_PINZA = 3, CH_MUNECA = 4;
float J1_C = 103.9, J2_C = 102.3;          // rectos
float Z_A = 0, Z_B = 115;                  // extremos del servo Z
float P_ABIERTA = 70, P_CERRADA = 99;      // pinza
int   NEUTRO_J4 = 1500;                    // muñeca 360° quieta
const float VEL = 20;                      // grados por segundo

float pos[16];                             // último ángulo enviado a cada canal

void pulso(int c, float us) { pca.setPWM(c, 0, (int)(us * 4096.0 / 20000.0 + 0.5)); }
void ang(int c, float a) { a = constrain(a, 0, 180); pos[c] = a; pulso(c, 500.0 + a * (1900.0 / 180.0)); }
void ir(int c, float dest, const __FlashStringHelper *txt) {
  Serial.print(F("   -> ")); Serial.print(txt); Serial.print(F(" (")); Serial.print(dest, 1); Serial.println(F(" grados)"));
  float paso = VEL * 0.02;
  while (fabs(pos[c] - dest) > 0.01) { ang(c, pos[c] + constrain(dest - pos[c], -paso, paso)); delay(20); }
  delay(1500);
}
void avisar(int n, const __FlashStringHelper *nombre, int canal) {
  Serial.println();
  Serial.print(F("===== MOTOR ")); Serial.print(n); Serial.print(F(": ")); Serial.print(nombre);
  Serial.print(F("  (canal ")); Serial.print(canal); Serial.println(F(" del PCA) ====="));
  for (int i = 0; i < n; i++) { digitalWrite(LED_BUILTIN, HIGH); delay(250); digitalWrite(LED_BUILTIN, LOW); delay(250); }
  delay(1000);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  Wire.begin();
  { unsigned long t = millis(); while (!Serial && millis() - t < 3000) {} }
  Serial.println(F("===== PRUEBA MOTOR POR MOTOR ====="));
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: el PCA9685 no responde. Revisar SDA->D2, SCL->D3, VCC->5V, GND."));
    while (true) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(100); }
  }
  Serial.println(F("PCA9685 OK"));
  pca.begin(); pca.setOscillatorFrequency(27000000); pca.setPWMFreq(50); delay(10);
  pulso(CH_MUNECA, NEUTRO_J4);
  ang(CH_J1, J1_C); ang(CH_J2, J2_C); ang(CH_Z, Z_B); ang(CH_PINZA, P_ABIERTA);
  Serial.println(F("Posicion inicial: J1 y J2 rectos, Z en 115, pinza abierta"));
  delay(3000);
}

void loop() {
  avisar(1, F("J1 hombro (base)"), CH_J1);
  ir(CH_J1, J1_C + 45, F("gira a la IZQUIERDA 45"));
  ir(CH_J1, J1_C - 45, F("gira a la DERECHA 45"));
  ir(CH_J1, J1_C, F("vuelve recto"));

  avisar(2, F("J2 codo"), CH_J2);
  ir(CH_J2, J2_C + 45, F("gira a la IZQUIERDA 45"));
  ir(CH_J2, J2_C - 45, F("gira a la DERECHA 45"));
  ir(CH_J2, J2_C, F("vuelve recto"));

  avisar(3, F("Z cremallera"), CH_Z);
  ir(CH_Z, Z_A, F("servo Z a 0: ANOTEN si la pinza quedo ARRIBA o ABAJO"));
  ir(CH_Z, 57, F("servo Z a la mitad"));
  ir(CH_Z, Z_B, F("servo Z a 115: ANOTEN si quedo ARRIBA o ABAJO"));

  avisar(4, F("Muneca J4 (servo 360)"), CH_MUNECA);
  Serial.println(F("   -> gira hacia un lado 1 s")); pulso(CH_MUNECA, NEUTRO_J4 + 100); delay(1000);
  Serial.println(F("   -> quieta 2 s (si se mueve, hay que ajustar el neutro)")); pulso(CH_MUNECA, NEUTRO_J4); delay(2000);
  Serial.println(F("   -> gira al otro lado 1 s")); pulso(CH_MUNECA, NEUTRO_J4 - 100); delay(1000);
  pulso(CH_MUNECA, NEUTRO_J4); delay(1500);

  avisar(5, F("Pinza"), CH_PINZA);
  ir(CH_PINZA, P_ABIERTA, F("abierta"));
  ir(CH_PINZA, P_CERRADA, F("cerrada actual (99)"));
  ir(CH_PINZA, 105, F("cerrando mas: 105"));
  ir(CH_PINZA, 110, F("cerrando mas: 110"));
  ir(CH_PINZA, 115, F("cerrando mas: 115 (ANOTEN cual cierra bien sin forzar)"));
  ir(CH_PINZA, P_ABIERTA, F("abierta"));

  Serial.println(F("\n===== FIN de la prueba. Se repite en 5 s ====="));
  delay(5000);
}
