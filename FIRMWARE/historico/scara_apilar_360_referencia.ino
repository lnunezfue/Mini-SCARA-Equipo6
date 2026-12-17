/*
  ===========================================================
   MINI SCARA v2 · APILAR CUBOS SOLO (automático) · MUÑECA J4 CON SERVO 360°
   Cinemática inversa + PID sobre modelo · Leonardo + PCA9685
  ===========================================================
  Nadie controla el brazo. Al prender (o al presionar RESET):
    1) va a home y espera 5 s
    2) para cada cubo: la CINEMÁTICA INVERSA calcula J1 y J2 para llegar
       a su casilla (lado DERECHO), baja, cierra la pinza, sube
    3) lo lleva a la torre (lado IZQUIERDO) y lo deja encima del anterior
    4) 3 torres de 2 cubos (el eje Z solo sube 44 mm)
    5) vuelve a home. RESET o 'go' = otra vez.
  Cubos de 20 mm. Posiciones: usar la PLANTILLA impresa a escala 1:1
  (plantilla_cubos.pdf), con la cruz debajo del eje de J1.
  Cada movimiento usa el PID SOBRE MODELO (simulado, valores estimados).
  Monitor serie (115200): imprime los ángulos de la IK en cada punto.
  MUÑECA (J4): servo de ROTACIÓN CONTINUA (360°) en el canal 4. No sabe su ángulo:
  gira por TIEMPO. Al agarrar cada cubo gira hacia un lado y al volver gira al revés
  el mismo tiempo (solo demostración, sin sensor).
  Si la muñeca se mueve sola cuando debería estar quieta: ajustar NEUTRO_J4
  (o escribir 'neutro 1510' en el Monitor serie hasta que quede quieta).
  LOGS (Monitor serie 115200): cada paso con tiempo [s], angulos de la IK y "ok en X s".
  Si algo falla sale "ERROR: ..." y al final un RESUMEN con el paso que fallo.
  LED: prendido = trabajando, apagado = OK, parpadeo = error, muy rapido al inicio = PCA no responde.
  Comandos: go · stop · home · estado · neutro US · giro US MS · pid on/off · graf on/off
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// =================== CALIBRACIÓN (ajustar en el robot) ===================
const int CANAL[5]  = {0, 1, 2, 4, 3};      // J1, J2, Z, J4, pinza -> canal del PCA
float CENTRO[5]     = {103.9, 102.3, 0, 94.5, 90};  // J1, J2, (Z no usa), J4, (pinza no usa): servo con la articulación recta
int   DIR[5]        = {1, 1, 1, 1, 1};       // -1 si un eje gira al revés
float PINZA_ABIERTA = 70, PINZA_CERRADA = 99;   // ángulo del servo de la pinza
float Z_ANG_ABAJO = 0, Z_ANG_ARRIBA = 115;   // servo Z: ángulo con la pinza abajo y arriba (si sube al revés, intercambiar)

// ---- muñeca J4 con servo 360° (rotación continua) ----
int   NEUTRO_J4 = 1500;   // µs en que el servo se queda QUIETO (ajustar si se mueve solo: 1480..1520)
int   GIRO_US   = 100;    // cuánto se aleja del neutro al girar (más = más rápido)
int   GIRO_MS   = 900;    // cuánto tiempo gira cada vez (más = más vuelta)
int   usMuneca  = 1500;   // pulso actual de la muñeca
float rawZ = -1, rawP = -1;   // prueba manual: ángulo directo del servo Z / pinza (-1 = no usar)

// =================== GEOMETRÍA ===================
const float L1 = 70.0, L2 = 60.0, MM_POR_GRADO = 0.384;
const float LIM_J = 90;

// =================== RANGO DE LAS PERILLAS ===================
// Con J2 limitado a ±90° el brazo solo llega a un anillo de 92 a 130 mm del eje de la base,
// por eso las perillas manejan alcance + ángulo (y el programa los convierte a X, Y).
const float R_MIN = 95,  R_MAX = 128;        // mm
const float A_MIN = -100, A_MAX = 100;       // grados
const float G_MIN = -90, G_MAX = 90;         // giro de la pinza (grados)
const int   PERILLA[5] = {A0, A1, A2, A3, A4};
const float FILTRO = 0.15;                   // suavizado de las perillas (0..1)
const float VEL_J = 90, VEL_Z = 40, VEL_P = 1.0;   // °/s, mm/s, recorrido de pinza/s
// MOVIMIENTO SUAVE: la referencia del PID avanza en rampa a esta velocidad máxima
const float SUAVE_J = 30;   // grados por segundo en J1 y J2
const float SUAVE_Z = 15;   // mm por segundo en Z
float g1 = 0, g2 = 0, gz = 36;   // destino final (la referencia t1,t2,tz camina hacia él)

// =================== PALETIZADO (demo) ===================
const float RX[3] = {112, 88, 124}, RY[3] = {-62, -88, -28};
const float DX[3] = {107, 96, 79}, DY[3] = {39, 62, 82};   // 3 lugares en fila (el eje Z solo sube 44 mm: no se apila)
const float CUBO = 20, Z_AGARRE = 3, Z_ALTO = 42;

// =================== ESTADO ===================
float q1 = 0, q2 = 0, zmm = 36, q4 = 0, pz = 0;          // posición actual (lo que se manda)
float t1 = 0, t2 = 0, tz = 36, t4 = 0, tp = 0;           // objetivo
float pot[5] = {512, 512, 512, 512, 512};
float px = 100, py = 0;
bool alcanzable = true, modoPerillas = false, detener = false;

// =================== CUBOS: DÓNDE ESTÁN Y DÓNDE SE APILAN ===================
// Todos a 118 mm del eje de J1 (ver plantilla_cubos.pdf). Ángulo 0 = adelante, + = izquierda.
const int   N_CUBOS = 4;                                   // cuántos cubos ponen (1 a 6)
const float R_CUBO  = 118;                                 // mm
const float ANG_CUBO[6]  = {-15, -33, -51, -69, -87, -105}; // casillas 1..6 (lado derecho)
const float ANG_TORRE[3] = {70, 45, 20};                   // torres A, B, C (lado izquierdo; A primero, la más lejana)
const int   POR_TORRE = 2;                                 // 2 cubos por torre: el Z solo sube 44 mm y con 3 la pinza
                                                           // quedaría a la altura del cubo de arriba y lo tumbaría al irse
const float ALTO_CUBO = 20;
const float Z_TOMAR = 3;                  // mm: altura para cerrar la pinza sobre un cubo en la mesa
char linea[32]; byte nl = 0;

// =================== LOGS ===================
int pasoN = 0;                       // número de paso de la secuencia
const __FlashStringHelper *pasoNombre = NULL;
const unsigned long TIMEOUT_MS = 15000;   // si un movimiento tarda más, se marca error
bool errorFlag = false;
void logT() { Serial.print('['); Serial.print(millis() / 1000.0, 1); Serial.print(F("s] ")); }
void logError(const __FlashStringHelper *m) { errorFlag = true; logT(); Serial.print(F("ERROR: ")); Serial.println(m); }

// =================== MODELO + PID (valores ESTIMADOS del informe) ===================
// eje 0 = J1, 1 = J2 (radianes) · eje 2 = Z (metros)
float Jm[3]   = {1.3e-3, 2.5e-4, 0.052};   // inercia (kg·m²) / masa móvil Z (kg)
float Bm[3]   = {2.0e-3, 5.0e-4, 0.10};    // fricción viscosa
float UMAX[3] = {0.21, 0.18, 9.5};         // par máx MG90S/SG90 (N·m) · fuerza máx en Z (N)
float KP[3]   = {0.083, 0.016, 20.8};
float KI[3]   = {0.005, 0.001, 60.0};
float KD[3]   = {0.0126, 0.0023, 1.36};
const float GRAV = 9.81;
float xs[3], vs[3], ie[3], us[3];          // posición, velocidad, integral, salida del PID
bool pidOn = true, grafOn = false;

float zMin() { return 0; }                    // z = 0 mm: pinza en lo más bajo
float zMax() { return fabs(Z_ANG_ARRIBA - Z_ANG_ABAJO) * MM_POR_GRADO; }   // 115° x 0.384 = 44 mm
float mapf(float v, float a, float b) { return a + (b - a) * v / 1023.0; }

void pulso(int canal, float us) { pca.setPWM(canal, 0, (int)(us * 4096.0 / 20000.0 + 0.5)); }
void escribirServo(int i, float ang) { pulso(CANAL[i], 500.0 + constrain(ang, 0.0, 180.0) * (1900.0 / 180.0)); }
void aplicar() {
  escribirServo(0, CENTRO[0] + DIR[0] * q1);
  escribirServo(1, CENTRO[1] + DIR[1] * q2);
  escribirServo(2, rawZ >= 0 ? rawZ : Z_ANG_ABAJO + (zmm / zMax()) * (Z_ANG_ARRIBA - Z_ANG_ABAJO));
  pulso(CANAL[3], usMuneca);                     // J4: servo 360°, pulso directo
  escribirServo(4, rawP >= 0 ? rawP : PINZA_ABIERTA + pz * (PINZA_CERRADA - PINZA_ABIERTA));
}

// ---------- cinemática inversa ----------
bool calcularIK(float x, float y, float &o1, float &o2) {
  float c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c2 < -1 || c2 > 1) return false;
  for (int s = 1; s >= -1; s -= 2) {
    float b2 = s * acos(c2);
    float b1 = atan2(y, x) - atan2(L2 * sin(b2), L1 + L2 * cos(b2));
    b1 = degrees(b1); b2 = degrees(b2);
    if (fabs(b1) <= LIM_J && fabs(b2) <= LIM_J) { o1 = b1; o2 = b2; return true; }
  }
  return false;
}
float munecaPara(float giro, float a1, float a2, float paso) {   // mantiene la pinza con el giro pedido
  float w = giro - a1 - a2;
  while (w >  paso / 2) w -= paso;
  while (w < -paso / 2) w += paso;
  return constrain(w, -LIM_J, LIM_J);
}

// ---------- un paso de 20 ms: PID sobre el modelo (J1, J2, Z) + J4/pinza directos ----------
float acercar(float a, float b, float maxPaso) { return a + constrain(b - a, -maxPaso, maxPaso); }
float refSI(int k) { return k == 0 ? radians(t1) : (k == 1 ? radians(t2) : tz / 1000.0); }
void pasoModelo(float dt) {
  for (int k = 0; k < 3; k++) {
    float r = refSI(k);
    if (!pidOn) { xs[k] = r; vs[k] = 0; ie[k] = 0; us[k] = 0; continue; }
    float e = r - xs[k];
    float u = KP[k] * e + KI[k] * (ie[k] + e * dt) - KD[k] * vs[k];   // derivada de la medida
    if (u > UMAX[k]) u = UMAX[k];
    else if (u < -UMAX[k]) u = -UMAX[k];
    else ie[k] += e * dt;                                              // anti-windup
    us[k] = u;
    float acc = (u - Bm[k] * vs[k] - (k == 2 ? Jm[k] * GRAV : 0)) / Jm[k];
    vs[k] += acc * dt; xs[k] += vs[k] * dt;
  }
}
void paso20ms() {
  t1 = acercar(t1, g1, SUAVE_J * 0.02); t2 = acercar(t2, g2, SUAVE_J * 0.02); tz = acercar(tz, gz, SUAVE_Z * 0.02);
  for (int i = 0; i < 4; i++) pasoModelo(0.005);
  q1 = constrain(degrees(xs[0]), -LIM_J, LIM_J);
  q2 = constrain(degrees(xs[1]), -LIM_J, LIM_J);
  zmm = constrain(xs[2] * 1000.0, zMin(), zMax());
  q4 = acercar(q4, t4, VEL_J * 0.02); pz = acercar(pz, tp, VEL_P * 0.02);
  aplicar();
  if (grafOn) {
    Serial.print(F("refJ1:")); Serial.print(t1, 1); Serial.print(F(",J1:")); Serial.print(q1, 1);
    Serial.print(F(",refJ2:")); Serial.print(t2, 1); Serial.print(F(",J2:")); Serial.print(q2, 1);
    Serial.print(F(",refZ:")); Serial.print(tz, 1); Serial.print(F(",Z:")); Serial.println(zmm, 1);
  }
}
bool llego() { return t1 == g1 && t2 == g2 && tz == gz && fabs(q1 - t1) < 1 && fabs(q2 - t2) < 1 && fabs(q4 - t4) < .5 && fabs(zmm - tz) < 1 && fabs(pz - tp) < .02 && fabs(vs[0]) < .05 && fabs(vs[1]) < .05; }

// ---------- perillas ----------
void leerPerillas() {
  for (int i = 0; i < 5; i++) pot[i] += FILTRO * (analogRead(PERILLA[i]) - pot[i]);
  float r = mapf(pot[0], R_MIN, R_MAX), ang = radians(mapf(pot[1], A_MIN, A_MAX));
  float x = r * cos(ang), y = r * sin(ang);
  float z = mapf(pot[2], zMin(), zMax()), g = mapf(pot[3], G_MIN, G_MAX);
  float a, b;
  alcanzable = calcularIK(x, y, a, b);
  if (alcanzable) { px = x; py = y; g1 = a; g2 = b; t4 = munecaPara(g, a, b, 180); }
  gz = z;                                     // la altura y la pinza siempre responden
  tp = constrain(pot[4] / 1023.0, 0.0, 1.0);
}

// ---------- serie ----------
void girarMuneca(int sentido); void paletizar(); void apilar(); void estado(); bool irA(float a1, float a2, float z, float a4, float p); void ganancias(char *l); void escalon(char *l);
void revisarSerie() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (!nl) continue;
      linea[nl] = 0; nl = 0;
      if (!strcmp(linea, "stop")) { detener = true; Serial.println(F("Detenido")); }
      else if (!strcmp(linea, "perillas")) { modoPerillas = true; detener = true; Serial.println(F("Modo perillas")); }
      else if (!strcmp(linea, "go")) { detener = false; rawZ = rawP = -1; apilar(); }
      else if (!strcmp(linea, "demo")) { modoPerillas = false; detener = false; paletizar(); modoPerillas = true; }
      else if (!strcmp(linea, "home")) { modoPerillas = false; detener = false; irA(0, 0, zMax(), 0, 0); Serial.println(F("En home. Escribe 'perillas' para volver.")); }
      else if (!strcmp(linea, "estado")) estado();
      else if (!strncmp(linea, "zs ", 3)) { detener = true; rawZ = atof(linea + 3); logT(); Serial.print(F("PRUEBA servo Z = ")); Serial.println(rawZ, 0); }
      else if (!strncmp(linea, "ps ", 3)) { detener = true; rawP = atof(linea + 3); logT(); Serial.print(F("PRUEBA servo pinza = ")); Serial.println(rawP, 0); }
      else if (!strcmp(linea, "libre")) { rawZ = rawP = -1; Serial.println(F("Prueba terminada")); }
      else if (!strncmp(linea, "neutro ", 7)) { NEUTRO_J4 = atoi(linea + 7); usMuneca = NEUTRO_J4; Serial.print(F("Neutro J4 = ")); Serial.println(NEUTRO_J4); }
      else if (!strncmp(linea, "giro ", 5)) { GIRO_US = atoi(strtok(linea + 5, " ")); char *m = strtok(NULL, " "); if (m) GIRO_MS = atoi(m); Serial.print(F("Giro: ")); Serial.print(GIRO_US); Serial.print(F(" us, ")); Serial.print(GIRO_MS); Serial.println(F(" ms")); girarMuneca(+1); girarMuneca(-1); }
      else if (!strcmp(linea, "pid on"))  { pidOn = true;  ie[0] = ie[1] = ie[2] = 0; xs[0] = radians(q1); xs[1] = radians(q2); xs[2] = zmm / 1000.0; Serial.println(F("PID on")); }
      else if (!strcmp(linea, "pid off")) { pidOn = false; Serial.println(F("PID off")); }
      else if (!strcmp(linea, "graf on"))  grafOn = true;
      else if (!strcmp(linea, "graf off")) grafOn = false;
      else if (!strncmp(linea, "g ", 2)) ganancias(linea + 2);
      else if (!strncmp(linea, "esc ", 4)) escalon(linea + 4);
      else Serial.println(F("Comandos: go · neutro US · giro US MS · estado · pid on/off · g j1|j2|z KP KI KD · esc j1|j2|z VALOR · graf on/off · demo · perillas · home · stop"));
    } else if (nl < sizeof(linea) - 1) linea[nl++] = c;
  }
}

// mueve (bloqueando) hasta un objetivo en ángulos; se puede cortar con "stop"
bool irA(float a1, float a2, float z, float a4, float p) {
  g1 = constrain(a1, -LIM_J, LIM_J); g2 = constrain(a2, -LIM_J, LIM_J); t4 = constrain(a4, -LIM_J, LIM_J);
  gz = constrain(z, zMin(), zMax()); tp = constrain(p, 0.0, 1.0);
  unsigned long tIni = millis();
  while (!llego()) {
    unsigned long t0 = millis();
    paso20ms(); revisarSerie();
    if (detener) { logT(); Serial.println(F("Detenido por comando 'stop'")); return false; }
    if (millis() - tIni > TIMEOUT_MS) {
      logError(F("TIMEOUT: el movimiento no termino en 15 s"));
      Serial.print(F("   paso ")); Serial.print(pasoN); Serial.print(F(" (")); Serial.print(pasoNombre); Serial.println(')');
      Serial.print(F("   destino J1/J2/Z = ")); Serial.print(g1, 1); Serial.print('/'); Serial.print(g2, 1); Serial.print('/'); Serial.print(gz, 1);
      Serial.print(F("  actual = ")); Serial.print(q1, 1); Serial.print('/'); Serial.print(q2, 1); Serial.print('/'); Serial.println(zmm, 1);
      return false;
    }
    while (millis() - t0 < 20) {}
  }
  for (int k = 0; k < 10; k++) { paso20ms(); delay(20); }   // 0,2 s para que asiente
  return true;
}
bool irXY(float x, float y, float z, float p) {
  float a, b;
  if (!calcularIK(x, y, a, b)) { Serial.println(F("Punto fuera de alcance")); return false; }
  px = x; py = y;
  return irA(a, b, z, munecaPara(0, a, b, 90), p);
}
void paletizar() {
  Serial.println(F("Paletizado: inicio (escribe stop para cortar)"));
  if (!irA(q1, q2, Z_ALTO, q4, 0)) return;
  for (int i = 0; i < 3; i++) {
    float zDejar = Z_AGARRE + 1;
    if (!irXY(RX[i], RY[i], Z_ALTO, 0)) return;
    if (!irXY(RX[i], RY[i], Z_AGARRE, 0)) return;
    if (!irA(t1, t2, Z_AGARRE, t4, 1)) return;          // cerrar
    if (!irXY(RX[i], RY[i], Z_ALTO, 1)) return;
    if (!irXY(DX[i], DY[i], Z_ALTO, 1)) return;
    if (!irXY(DX[i], DY[i], zDejar, 1)) return;
    if (!irA(t1, t2, zDejar, t4, 0)) return;             // abrir
    if (!irXY(DX[i], DY[i], Z_ALTO, 0)) return;
    Serial.print(F("Cubo ")); Serial.print(i + 1); Serial.println(F(" colocado"));
  }
  irA(0, 0, zMax(), 0, 0);
  Serial.println(F("Paletizado: listo. Vuelvo a las perillas."));
}
void estado() {
  Serial.print(F("Punta: X=")); Serial.print(px, 1); Serial.print(F(" Y=")); Serial.print(py, 1);
  Serial.print(F(" Z=")); Serial.print(zmm, 1); Serial.print(alcanzable ? F("  (alcanzable)") : F("  (FUERA de alcance)"));
  Serial.print(F(" | J1=")); Serial.print(q1, 1); Serial.print(F(" J2=")); Serial.print(q2, 1);
  Serial.print(F(" J4=")); Serial.print(q4, 1); Serial.print(F(" pinza=")); Serial.println(pz, 2);
  Serial.print(pidOn ? F("PID on") : F("PID off"));
  for (int k = 0; k < 3; k++) { Serial.print(k == 0 ? F(" | J1 ") : (k == 1 ? F(" | J2 ") : F(" | Z "))); Serial.print(KP[k], 4); Serial.print(' '); Serial.print(KI[k], 4); Serial.print(' '); Serial.print(KD[k], 4); }
  Serial.println();
  Serial.print(F("Perillas A0..A4: "));
  for (int i = 0; i < 5; i++) { Serial.print((int)pot[i]); Serial.print(' '); }
  Serial.println();
}

int ejeDe(const char *n) { if (!strncmp(n, "j1", 2)) return 0; if (!strncmp(n, "j2", 2)) return 1; if (n[0] == 'z') return 2; return -1; }
void ganancias(char *l) {
  int k = ejeDe(l); char *p = strchr(l, ' ');
  if (k < 0 || !p) { Serial.println(F("Uso: g j1 KP KI KD")); return; }
  KP[k] = atof(strtok(p, " ")); char *b = strtok(NULL, " "), *c = strtok(NULL, " ");
  if (b) KI[k] = atof(b); if (c) KD[k] = atof(c); ie[k] = 0; estado();
}
// escalón: las perillas se congelan, la referencia salta y se registran 3 s
void escalon(char *l) {
  int k = ejeDe(l); char *p = strchr(l, ' ');
  if (k < 0 || !p) { Serial.println(F("Uso: esc j1 30  |  esc z 50")); return; }
  float v = atof(p + 1);
  modoPerillas = false;
  if (k == 0) g1 = t1 = constrain(v, -LIM_J, LIM_J); else if (k == 1) g2 = t2 = constrain(v, -LIM_J, LIM_J); else gz = tz = constrain(v, zMin(), zMax());   // escalón puro (sin rampa)
  Serial.println(F("t_ms,referencia,posicion_modelo,salida_pid"));
  unsigned long t0 = millis();
  for (int n = 0; n < 150; n++) {
    unsigned long tc = millis();
    paso20ms();
    float r = k == 0 ? t1 : (k == 1 ? t2 : tz), x = k == 0 ? q1 : (k == 1 ? q2 : zmm);
    Serial.print(millis() - t0); Serial.print(','); Serial.print(r, 2); Serial.print(',');
    Serial.print(x, 2); Serial.print(','); Serial.println(us[k], 4);
    while (millis() - tc < 20) {}
  }
  Serial.println(F("FIN (escribe 'perillas' para volver)"));
}

// ---------- secuencia automática: agarrar un bloque con IK ----------
bool irPunto(const __FlashStringHelper *nombre, float x, float y, float z, float p) {
  float a, b;
  pasoN++; pasoNombre = nombre;
  logT(); Serial.print(F("Paso ")); Serial.print(pasoN); Serial.print(' '); Serial.print(nombre); Serial.print(F(": X=")); Serial.print(x, 0); Serial.print(F(" Y=")); Serial.print(y, 0);
  Serial.print(F(" Z=")); Serial.print(z, 0);
  if (!calcularIK(x, y, a, b)) { Serial.println(); logError(F("punto FUERA DE ALCANCE de la IK (92-130 mm)")); return false; }
  Serial.print(F("  -> IK: J1=")); Serial.print(a, 1); Serial.print(F("  J2=")); Serial.print(b, 1);
  Serial.print(F("  servo J1=")); Serial.print(CENTRO[0] + DIR[0] * a, 1); Serial.print(F(" J2=")); Serial.print(CENTRO[1] + DIR[1] * b, 1);
  Serial.print(F(" pinza=")); Serial.println(p > .5 ? F("cerrada") : F("abierta"));
  unsigned long t0 = millis();
  bool ok = irXY(x, y, z, p);
  if (ok) { logT(); Serial.print(F("   ok en ")); Serial.print((millis() - t0) / 1000.0, 1); Serial.println(F(" s")); }
  return ok;
}
// gira la muñeca (servo 360°) por tiempo, manteniendo el resto del brazo quieto
void girarMuneca(int sentido) {
  logT(); Serial.print(F("Muneca gira ")); Serial.println(sentido > 0 ? F("-> (agarre)") : F("<- (regreso)"));
  usMuneca = NEUTRO_J4 + sentido * GIRO_US;
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)GIRO_MS) { unsigned long tc = millis(); paso20ms(); while (millis() - tc < 20) {} }
  usMuneca = NEUTRO_J4;
  for (int k = 0; k < 10; k++) { paso20ms(); delay(20); }
}
float px_(float ang) { return R_CUBO * cos(radians(ang)); }
float py_(float ang) { return R_CUBO * sin(radians(ang)); }
bool apilarPasos(int &hechos);
void apilar() {
  int hechos = 0; pasoN = 0; errorFlag = false;
  logT(); Serial.println(F("=== Apilar cubos: inicio ==="));
  unsigned long t0 = millis();
  digitalWrite(LED_BUILTIN, HIGH);
  bool ok = apilarPasos(hechos);
  Serial.println(F("==================== RESUMEN ===================="));
  Serial.print(F("Cubos colocados: ")); Serial.print(hechos); Serial.print('/'); Serial.println(N_CUBOS);
  Serial.print(F("Tiempo total: ")); Serial.print((millis() - t0) / 1000.0, 1); Serial.println(F(" s"));
  if (ok && !errorFlag) Serial.println(F("RESULTADO: OK, secuencia completa"));
  else { errorFlag = true; Serial.print(F("RESULTADO: FALLO en el paso ")); Serial.print(pasoN); Serial.print(F(" (")); Serial.print(pasoNombre); Serial.println(')'); }
  Serial.println(F("Nota: los servos no informan su posicion. Si el log dice OK pero el"));
  Serial.println(F("cubo no quedo bien, el fallo es mecanico (Z_TOMAR, pinza o posicion de la hoja)."));
  Serial.println(F("================================================="));
  digitalWrite(LED_BUILTIN, LOW);
}
bool apilarPasos(int &hechos) {
  pasoNombre = F("subir y abrir"); if (!irA(q1, q2, zMax(), q4, 0)) return false;
  for (int i = 0; i < N_CUBOS; i++) {
    int torre = i / POR_TORRE, nivel = i % POR_TORRE;
    float cx = px_(ANG_CUBO[i]), cy = py_(ANG_CUBO[i]);
    float tx = px_(ANG_TORRE[torre]), ty = py_(ANG_TORRE[torre]);
    float zDejar = Z_TOMAR + ALTO_CUBO * nivel + 1;
    logT(); Serial.print(F("--- Cubo ")); Serial.print(i + 1); Serial.print(F(" -> torre ")); Serial.print((char)('A' + torre));
    Serial.print(F(", nivel ")); Serial.println(nivel + 1);
    if (!irPunto(F("Sobre el cubo"),    cx, cy, zMax(), 0)) return false;
    if (!irPunto(F("Bajar"),            cx, cy, Z_TOMAR, 0)) return false;
    logT(); Serial.println(F("Cerrar pinza")); pasoNombre = F("cerrar pinza");
    if (!irA(t1, t2, Z_TOMAR, t4, 1)) return false;
    if (!irPunto(F("Subir con cubo"),   cx, cy, zMax(), 1)) return false;
    girarMuneca(+1);                                     // gira con el cubo
    if (!irPunto(F("Sobre la torre"),   tx, ty, zMax(), 1)) return false;
    if (!irPunto(F("Bajar a la torre"), tx, ty, zDejar, 1)) return false;
    logT(); Serial.println(F("Abrir pinza")); pasoNombre = F("abrir pinza");
    if (!irA(t1, t2, zDejar, t4, 0)) return false;
    if (!irPunto(F("Subir"),            tx, ty, zMax(), 0)) return false;
    girarMuneca(-1);                                     // vuelve a girar al revés
    hechos++;
    logT(); Serial.print(F("Cubo ")); Serial.print(i + 1); Serial.println(F(" colocado"));
  }
  pasoNombre = F("volver a home");
  if (!irA(0, 0, zMax(), 0, 0)) return false;
  logT(); Serial.println(F("=== Listo. RESET o 'go' para repetir ==="));
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();                          // Leonardo: SDA = D2, SCL = D3
  { unsigned long t = millis(); while (!Serial && millis() - t < 3000) {} }   // espera al Monitor serie (si hay laptop)
  Serial.println(F("===== MINI SCARA - apilar 4 cubos - IK + PID sobre modelo ====="));
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: el PCA9685 no responde en I2C (0x40)."));
    Serial.println(F("Revisar: SDA->D2, SCL->D3, VCC->5V, GND->GND del Leonardo."));
    pinMode(LED_BUILTIN, OUTPUT);
    while (true) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(100); }   // LED muy rapido = error PCA
  }
  Serial.println(F("PCA9685 OK (0x40)"));
  Serial.print(F("Calibracion: J1=")); Serial.print(CENTRO[0], 1); Serial.print(F(" J2=")); Serial.print(CENTRO[1], 1);
  Serial.print(F(" Z ")); Serial.print(Z_ANG_ABAJO, 0); Serial.print('-'); Serial.print(Z_ANG_ARRIBA, 0);
  Serial.print(F(" pinza ")); Serial.print(PINZA_ABIERTA, 0); Serial.print('/'); Serial.print(PINZA_CERRADA, 0);
  Serial.print(F(" munecaNeutro=")); Serial.println(NEUTRO_J4);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  pinMode(LED_BUILTIN, OUTPUT);
  usMuneca = NEUTRO_J4;
  q1 = 0; q2 = 0; zmm = zMax(); q4 = 0; pz = 0;   // arranca en home
  t1 = 0; t2 = 0; tz = zMax(); g1 = 0; g2 = 0; gz = zMax();
  xs[0] = 0; xs[1] = 0; xs[2] = zMax() / 1000.0;
  aplicar();
  for (int i = 0; i < 5; i++) pot[i] = analogRead(PERILLA[i]);
  delay(500);
  Serial.println(F("Home. Empiezo en 5 s..."));
  for (int k = 0; k < 250; k++) { paso20ms(); delay(20); }   // 3 s quieto en home
  apilar();
}

void loop() {
  unsigned long t0 = millis();
  revisarSerie();
  if (modoPerillas) leerPerillas();
  paso20ms();
  if (modoPerillas) digitalWrite(LED_BUILTIN, alcanzable ? HIGH : ((millis() / 200) % 2));
  else digitalWrite(LED_BUILTIN, errorFlag ? ((millis() / 150) % 2) : LOW);   // parpadeo = hubo error (ver log)
  while (millis() - t0 < 20) {}
}
