/*
  CALIBRAR SERVOS · Mini SCARA v2 · Arduino LEONARDO + PCA9685 + servos 180°
  Mismo cableado que scara_perillas_leonardo (5 perillas en A0..A4).

  Perilla A0 (alcance) = ELIGE el servo:  izquierda ... derecha
        J1 base | J2 codo | Z | J4 muñeca | pinza
  Perilla A1 (ángulo)  = MUEVE ese servo de 0° a 180° (despacio).
  Los demás servos se quedan donde los dejaron (empiezan en 90°).

  Abran el Monitor serie (115200): cada medio segundo dice qué servo
  están moviendo y en qué ángulo está. Anoten el número y pónganlo en
  la sección CALIBRACIÓN de scara_perillas_leonardo.
  El LED parpadea 1 vez (J1), 2 (J2), 3 (Z), 4 (J4) o 5 (pinza) para
  indicar qué servo está elegido.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

const int CANAL[5] = {0, 1, 2, 4, 3};      // J1, J2, Z, J4, pinza
const char *NOMBRE[5] = {"J1 base", "J2 codo", "Z altura", "J4 muneca", "pinza"};
float ang[5] = {90, 90, 90, 90, 90};
float potSel = 0, potAng = 512, objFijo = 90;
const float VEL = 60;                       // grados por segundo

void escribir(int i) { pca.setPWM(CANAL[i], 0, (int)((500.0 + ang[i] * 1900.0 / 180.0) * 4096.0 / 20000.0 + 0.5)); }

void setup() {
  Serial.begin(115200);
  Wire.begin();
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  for (int i = 0; i < 5; i++) escribir(i);
  pinMode(LED_BUILTIN, OUTPUT);
  potSel = analogRead(A0); potAng = analogRead(A1);
}

void loop() {
  static unsigned long tImp = 0;
  potSel += 0.2 * (analogRead(A0) - potSel);
  potAng += 0.05 * (analogRead(A1) - potAng);      // filtro más fuerte contra el temblor
  int sel = constrain((int)(potSel * 5 / 1024), 0, 4);
  float nuevo = potAng * 180.0 / 1023.0;
  if (fabs(nuevo - objFijo) > 1.0) objFijo = nuevo;   // ignora cambios menores a 1° (ruido)
  float objetivo = objFijo;
  float paso = VEL * 0.02;
  ang[sel] += constrain(objetivo - ang[sel], -paso, paso);
  escribir(sel);

  // LED: parpadea (sel+1) veces cada 2 s
  unsigned long t = millis() % 2000;
  int n = t / 250;
  digitalWrite(LED_BUILTIN, (n < 2 * (sel + 1) && n % 2 == 0) ? HIGH : LOW);

  if (millis() - tImp > 500) {
    tImp = millis();
    Serial.print(F(">> Moviendo: ")); Serial.print(NOMBRE[sel]);
    Serial.print(F(" (canal ")); Serial.print(CANAL[sel]); Serial.print(F(") = "));
    Serial.print(ang[sel], 1); Serial.print(F(" grados    |  "));
    for (int i = 0; i < 5; i++) { Serial.print(NOMBRE[i]); Serial.print('='); Serial.print(ang[i], 0); Serial.print(F("  ")); }
    Serial.println();
  }
  delay(20);
}
