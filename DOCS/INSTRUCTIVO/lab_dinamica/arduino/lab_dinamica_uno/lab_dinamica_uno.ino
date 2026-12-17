/*
  ===========================================================
   Lab de dinámica · Mini SCARA v2 · Arduino UNO
  ===========================================================
  - Ejecuta una trayectoria quíntica coordinada en los 4 GDL (J1, J2, Z, J4)
    con duración común T (ec. 5 de la guía).
  - Muestrea 2 potenciómetros con la MISMA base de tiempo (20 ms):
      A0 -> J1 (base)      A1 -> Z (piñón; calibrado directamente en mm)
  - Envía CSV por el puerto serie (115200 baudios):
      tiempo_ms,ref1,ref2,ref3,ref4,medida1,medida3
    ref1, ref2, ref4, medida1 en grados; ref3 y medida3 en mm.

  Comandos (Monitor serie, "Nueva línea"):
    l            trayectoria lenta  (T = 4 s)
    r            trayectoria rápida (T = 2 s)
    t SEG        trayectoria con otra duración, p. ej. "t 3"
    c            modo calibración: imprime ADC cada 200 ms (envía "x" para salir)
    m Q1 Q2 Z Q4 mover lento a una pose (grados, grados, mm, grados) para calibrar
    h            volver a la pose inicial q0
    x            detener

  Conexiones (fuente de 5 V externa para los servos, GND común con el UNO):
    Servos: J1 D3 · J2 D5 · Z D6 · J4 D10 · pinza D9
    Potenciómetros: extremos a 5V y GND del UNO; cursor J1 -> A0, cursor Z -> A1
*/
#include <Servo.h>

// ---------- calibración de servos (igual que mini_scara_uno.ino) ----------
const int PIN[5]   = {3, 5, 6, 10, 9};
float CENTRO[5]    = {90, 90, 90, 90, 90};
int   DIR[5]       = {1, 1, 1, 1, 1};
const float Z_CENTRO = 36;          // mm, punta de los dedos con el servo Z a 90°
const float MM_POR_GRADO = 0.384;   // piñón r = 22 mm
const float PINZA = 70;             // pinza abierta (fija durante la práctica)

// ---------- calibración de potenciómetros (Tabla 5, ec. de la guía) ----------
// q = qmin + (ADC - ADCmin) / (ADCmax - ADCmin) * (qmax - qmin)
// Mide el ADC en dos posiciones conocidas y escribe aquí los valores.
float A_QMIN = -45, A_QMAX = 45;   int A_ADCMIN = 358, A_ADCMAX = 665;   // J1 en grados (valores de ejemplo)
float B_QMIN = 20,  B_QMAX = 60;   int B_ADCMIN = 412, B_ADCMAX = 610;   // Z en mm (valores de ejemplo)

// ---------- trayectoria (Tabla 3) ----------
float Q0[4] = {-45, 60, 60, -45};   // grados, grados, mm, grados
float QF[4] = { 45, -45, 20,  45};
const unsigned long TS = 20;        // periodo de muestreo (ms)

Servo sv[5];
float qact[4] = {0, 0, Z_CENTRO, 0};
bool parar = false;
char linea[48]; byte nl = 0;

void escribir(const float q[4]) {
  float a[4] = {CENTRO[0] + DIR[0] * q[0], CENTRO[1] + DIR[1] * q[1],
                CENTRO[2] + DIR[2] * (q[2] - Z_CENTRO) / MM_POR_GRADO, CENTRO[3] + DIR[3] * q[3]};
  for (int i = 0; i < 4; i++) sv[i].writeMicroseconds((int)(500.0 + constrain(a[i], 0, 180) * (1900.0 / 180.0)));
  for (int i = 0; i < 4; i++) qact[i] = q[i];
}

int leerADC(int pin) {               // promedio de 4 lecturas
  long s = 0; for (int k = 0; k < 4; k++) s += analogRead(pin); return (int)(s / 4);
}
float estimar(int adc, float qmin, float qmax, int amin, int amax) {
  return qmin + (float)(adc - amin) / (float)(amax - amin) * (qmax - qmin);
}

float quintica(float q0, float qf, float s) {
  s = constrain(s, 0.0, 1.0);
  return q0 + (qf - q0) * (10 * s * s * s - 15 * s * s * s * s + 6 * s * s * s * s * s);
}

void revisarParada() {
  while (Serial.available()) { char c = Serial.read(); if (c == 'x') parar = true; }
}

// Movimiento quíntico de qact a destino en T segundos. Si registrar, imprime CSV.
void mover(const float destino[4], float T, bool registrar) {
  float ini[4]; for (int i = 0; i < 4; i++) ini[i] = qact[i];
  float q[4];
  parar = false;
  if (registrar) Serial.println(F("tiempo_ms,ref1,ref2,ref3,ref4,medida1,medida3"));
  unsigned long t0 = millis(), tsig = t0;
  unsigned long durTotal = (unsigned long)(T * 1000) + (registrar ? 1000 : 0);   // +1 s quieto al final
  while (true) {
    unsigned long t = millis() - t0;
    float s = (float)t / (T * 1000.0);
    for (int i = 0; i < 4; i++) q[i] = quintica(ini[i], destino[i], s);
    escribir(q);
    if (registrar) {
      int a0 = leerADC(A0), a1 = leerADC(A1);
      Serial.print(t); Serial.print(',');
      for (int i = 0; i < 4; i++) { Serial.print(q[i], 2); Serial.print(','); }
      Serial.print(estimar(a0, A_QMIN, A_QMAX, A_ADCMIN, A_ADCMAX), 2); Serial.print(',');
      Serial.println(estimar(a1, B_QMIN, B_QMAX, B_ADCMIN, B_ADCMAX), 2);
    }
    if (t >= durTotal) break;
    revisarParada();
    if (parar) { Serial.println(F("DETENIDO")); return; }
    tsig += TS;
    while ((long)(millis() - tsig) < 0) {}    // base de tiempo común: 20 ms
  }
  if (registrar) Serial.println(F("FIN"));
}

void calibracion() {
  Serial.println(F("adc_A0,adc_A1,est_J1_deg,est_Z_mm   (envia x para salir)"));
  parar = false;
  while (!parar) {
    int a0 = leerADC(A0), a1 = leerADC(A1);
    Serial.print(a0); Serial.print(','); Serial.print(a1); Serial.print(',');
    Serial.print(estimar(a0, A_QMIN, A_QMAX, A_ADCMIN, A_ADCMAX), 2); Serial.print(',');
    Serial.println(estimar(a1, B_QMIN, B_QMAX, B_ADCMIN, B_ADCMAX), 2);
    unsigned long t = millis(); while (millis() - t < 200) revisarParada();
  }
}

void ensayo(float T) {
  Serial.println(F("# yendo a q0..."));
  mover(Q0, 3.0, false); delay(1000);
  Serial.print(F("# trayectoria T = ")); Serial.print(T, 1); Serial.println(F(" s"));
  mover(QF, T, true);
}

void ejecutar(char *l) {
  char *c = strtok(l, " ");
  if (!c) return;
  if (!strcmp(c, "l")) ensayo(4.0);
  else if (!strcmp(c, "r")) ensayo(2.0);
  else if (!strcmp(c, "t")) { char *a = strtok(NULL, " "); if (a) ensayo(constrain(atof(a), 1.0, 10.0)); }
  else if (!strcmp(c, "c")) calibracion();
  else if (!strcmp(c, "h")) mover(Q0, 3.0, false);
  else if (!strcmp(c, "m")) {
    float d[4]; for (int i = 0; i < 4; i++) { char *a = strtok(NULL, " "); if (!a) return; d[i] = atof(a); }
    d[0] = constrain(d[0], -90, 90); d[1] = constrain(d[1], -90, 90); d[2] = constrain(d[2], 6, 66); d[3] = constrain(d[3], -90, 90);
    mover(d, 3.0, false); Serial.println(F("# listo"));
  }
  else Serial.println(F("Comandos: l | r | t SEG | c | m Q1 Q2 Z Q4 | h | x"));
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) sv[i].attach(PIN[i], 500, 2400);
  sv[4].writeMicroseconds((int)(500.0 + PINZA * (1900.0 / 180.0)));
  escribir(qact);                    // pose de montaje: brazos rectos, Z al centro
  Serial.println(F("# Lab dinamica listo. Comandos: l | r | t SEG | c | m Q1 Q2 Z Q4 | h | x"));
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (nl) { linea[nl] = 0; nl = 0; ejecutar(linea); } }
    else if (nl < sizeof(linea) - 1) linea[nl++] = ch;
  }
}
