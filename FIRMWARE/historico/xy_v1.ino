/*
  MINI SCARA · GRABAR EN COORDENADAS X, Y + REPETIR
  Tu das la posicion en X y Y (milimetros); el programa calcula J1 y J2 con la CINEMATICA INVERSA
  y los mueve COORDINADOS (la punta va en linea recta).
     X = hacia ADELANTE del robot (desde el eje J1)      Y = hacia la IZQUIERDA (+) / DERECHA (-)
     Centro (brazo recto) = X 130, Y 0.  El brazo llega a puntos entre 92 y 130 mm del eje J1.
  Teclas (Monitor serie, escribir y Enter):
     w = adelante 1 mm   s = atras 1 mm   a = izquierda 1 mm   d = derecha 1 mm
     W S A D (mayuscula) = 5 mm          x 115 / y -40 = ir directo a esa coordenada
     k = esta bien: GUARDAR y pasar al siguiente paso
     zdir = invertir la cremallera si va al reves      stop = cortar
  Comandos: grabar · go (repetir) · ver (mostrar coordenadas) 
  Canales: J1=0, J2=5, Z=7 (servo 360), muneca=4, pinza=3.  Datos en EEPROM (no se borran con RESET).
*/
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

const int CH_J1 = 0, CH_J2 = 5, CH_Z = 7, CH_MUN = 4, CH_PINZA = 3;
const float CENTRO_J1 = 103.9, CENTRO_J2 = 102.3;
const float PINZA_ABIERTA = 40;
const int NEUTRO_Z = 1500, VEL_Z = 150;
int DIR_Z = 1;                                           // "zdir" lo invierte si la cremallera va al reves
const float VEL_BRAZO = 25;                              // grados/s (suave)
const int N = 4;                                         // cajas

// posiciones de partida (de la IK) para no empezar de cero
const float L1 = 70, L2 = 60, R_CUBO = 124;
const float ANG_CUBO[4] = {-19, -37, -55, -73}, ANG_TORRE[2] = {70, 45};

struct Caja {
  float xc, yc;        // punta en la caja (mm)
  long  tBajarC;       // ms bajando hasta la caja
  float pinzaC;        // angulo de pinza cerrada
  long  tSubirC;       // ms subiendo con la caja
  float xt, yt;        // punta en la torre (mm)
  long  tBajarT;       // ms bajando en la torre
  long  tSubirT;       // ms subiendo sin caja
};
struct Datos { long magia; long tSubirIni; long dirZ; Caja c[N]; } D;
const long MAGIA = 0x5CA4A0C2;

float aJ1 = 0, aJ2 = 0, pinza = PINZA_ABIERTA;   // estado actual (grados respecto a recto)
float pX = 130, pY = 0;                          // punta actual (mm)
const float VEL_XY = 30;                         // mm/s en linea recta
char linea[24]; byte nl = 0;
bool hayLinea = false, enter = false, detener = false;

void pulso(int c, float us) { pca.setPWM(c, 0, (int)(us * 4096.0 / 20000.0 + 0.5)); }
void ang(int c, float a) { a = constrain(a, 0, 180); pulso(c, 500.0 + a * (1900.0 / 180.0)); }
void aplicar() { ang(CH_J1, CENTRO_J1 + aJ1); ang(CH_J2, CENTRO_J2 + aJ2); ang(CH_PINZA, pinza); }

bool ik(float x, float y, float &a, float &b) {
  float c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c2 > 1 && c2 < 1.001) c2 = 1;               // el centro (130, 0) justo en el borde
  if (c2 < -1 || c2 > 1) return false;
  for (int s = 1; s >= -1; s -= 2) {
    float q2 = s * acos(c2), q1 = atan2(y, x) - atan2(L2 * sin(q2), L1 + L2 * cos(q2));
    q1 = degrees(q1); q2 = degrees(q2);
    if (fabs(q1) <= 90 && fabs(q2) <= 90) { a = q1; b = q2; return true; }
  }
  return false;
}

// lee el serie: una linea completa queda en 'linea'; ENTER vacio u "ok" -> enter = true
void leer() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      linea[nl] = 0;
      if (nl == 0 || !strcmp(linea, "ok") || !strcmp(linea, "k") || !strcmp(linea, ".")) enter = true;
      else if (!strcmp(linea, "zdir")) { DIR_Z = -DIR_Z; Serial.print(F("Cremallera invertida, DIR_Z = ")); Serial.println(DIR_Z); }
      else if (!strcmp(linea, "stop")) { detener = true; Serial.println(F("STOP")); }
      else hayLinea = true;
      nl = 0;
    } else if (nl < sizeof(linea) - 1) linea[nl++] = c;
  }
}
void tick() { unsigned long t = millis(); leer(); while (millis() - t < 20) {} }

// mueve el brazo suave hasta (a, b)
void brazoA(float a, float b) {
  a = constrain(a, -90, 90); b = constrain(b, -90, 90);
  float paso = VEL_BRAZO * 0.02;
  while ((fabs(aJ1 - a) > 0.01 || fabs(aJ2 - b) > 0.01) && !detener) {
    aJ1 += constrain(a - aJ1, -paso, paso); aJ2 += constrain(b - aJ2, -paso, paso);
    aplicar(); tick();
  }
}
// forward kinematics
void fk(float a, float b, float &x, float &y) { float r1 = radians(a), r2 = radians(a + b); x = L1 * cos(r1) + L2 * cos(r2); y = L1 * sin(r1) + L2 * sin(r2); }
// mueve la PUNTA en linea recta hasta (x, y): en cada paso la IK calcula J1 y J2 (movimiento coordinado).
// Si la recta pasa por una zona a la que no llega (muy cerca de la base), va por articulaciones.
bool brazoXY(float x, float y) {
  float a, b;
  if (!ik(x, y, a, b)) { Serial.print(F("   FUERA DE ALCANCE: X=")); Serial.print(x, 0); Serial.print(F(" Y=")); Serial.print(y, 0); Serial.println(F("  (debe estar a 92-130 mm del eje)")); return false; }
  float x0 = pX, y0 = pY, L = sqrt((x - x0) * (x - x0) + (y - y0) * (y - y0));
  int n = (int)(L / (VEL_XY * 0.02)); if (n < 1) n = 1;
  bool recta = true;
  for (int i = 1; i <= n && recta; i++) { float aa, bb; if (!ik(x0 + (x - x0) * i / n, y0 + (y - y0) * i / n, aa, bb)) recta = false; }
  if (recta) {
    for (int i = 1; i <= n && !detener; i++) { float aa, bb; ik(x0 + (x - x0) * i / n, y0 + (y - y0) * i / n, aa, bb); aJ1 = aa; aJ2 = bb; aplicar(); tick(); }
  } else brazoA(a, b);
  pX = x; pY = y; return true;
}
void pinzaA(float p) { while (fabs(pinza - p) > 0.5 && !detener) { pinza += constrain(p - pinza, -1.0, 1.0); aplicar(); tick(); } pinza = p; aplicar(); }
void zMover(int sentido, long ms) {
  pulso(CH_Z, NEUTRO_Z + sentido * DIR_Z * VEL_Z);
  unsigned long t0 = millis(); while (millis() - t0 < (unsigned long)ms && !detener) tick();
  pulso(CH_Z, NEUTRO_Z);
  for (int k = 0; k < 10; k++) tick();
}

void ver();
// ===== ENSEÑAR =====
void mostrarBrazo() { Serial.print(F("   X=")); Serial.print(pX, 0); Serial.print(F(" mm  Y=")); Serial.print(pY, 0); Serial.print(F(" mm   (J1=")); Serial.print(aJ1, 1); Serial.print(F(" J2=")); Serial.print(aJ2, 1); Serial.println(')'); }
bool ensenarBrazo(const __FlashStringHelper *que, float x, float y, float &gx, float &gy) {
  Serial.print(F(">> ")); Serial.println(que);
  Serial.println(F("   voy a un punto aproximado... acomoda con w/s (adelante/atras) y a/d (izq/der), k = guardar"));
  brazoXY(x, y); mostrarBrazo();
  enter = false; hayLinea = false;
  while (!enter && !detener) {
    tick();
    if (hayLinea) {
      hayLinea = false;
      float nx = pX, ny = pY;
      if (linea[0] == 'x' && linea[1] == ' ') nx = atof(linea + 2);
      else if (linea[0] == 'y' && linea[1] == ' ') ny = atof(linea + 2);
      else for (byte i = 0; linea[i]; i++) {
        char k = linea[i];
        if (k == 'w') nx += 1; else if (k == 's') nx -= 1; else if (k == 'W') nx += 5; else if (k == 'S') nx -= 5;
        else if (k == 'a') ny += 1; else if (k == 'd') ny -= 1; else if (k == 'A') ny += 5; else if (k == 'D') ny -= 5;
      }
      brazoXY(nx, ny); mostrarBrazo();
    }
  }
  gx = pX; gy = pY;
  Serial.print(F("   GUARDADO X=")); Serial.print(gx, 0); Serial.print(F(" Y=")); Serial.println(gy, 0);
  return !detener;
}
bool ensenarZ(const __FlashStringHelper *que, int sentido, long &t) {
  Serial.print(F(">> ")); Serial.print(que);
  Serial.println(F("   (se mueve despacio: escribe k + Enter cuando este en el lugar)"));
  enter = false;
  pulso(CH_Z, NEUTRO_Z + sentido * DIR_Z * VEL_Z);
  unsigned long t0 = millis();
  while (!enter && !detener && millis() - t0 < 8000) tick();
  pulso(CH_Z, NEUTRO_Z);
  t = millis() - t0;
  Serial.print(F("   GUARDADO ")); Serial.print(t); Serial.println(F(" ms"));
  for (int k = 0; k < 10; k++) tick();
  return !detener;
}
bool ensenarPinza(float &p) {
  Serial.println(F(">> CERRAR la pinza   (se cierra despacio: k + Enter cuando agarre bien la caja)"));
  enter = false;
  while (!enter && !detener && pinza < 170) { pinza += 0.5; aplicar(); tick(); }
  p = pinza;
  Serial.print(F("   GUARDADO pinza cerrada = ")); Serial.println(p, 0);
  return !detener;
}
void grabar() {
  detener = false;
  Serial.println(F("\n========== MODO GRABAR =========="));
  Serial.println(F(">> CENTRAR")); pinzaA(PINZA_ABIERTA); brazoXY(130, 0);
  if (!ensenarZ(F("SUBIR la cremallera ARRIBA del todo"), +1, D.tSubirIni)) return;
  for (int i = 0; i < N; i++) {
    Caja &c = D.c[i];
    float a, b;
    Serial.print(F("\n----- CAJA ")); Serial.print(i + 1); Serial.print(F(" -> punto ")); Serial.println(i < 2 ? 'A' : 'B');
    a = R_CUBO * cos(radians(ANG_CUBO[i])); b = R_CUBO * sin(radians(ANG_CUBO[i]));   // punto aproximado
    if (!ensenarBrazo(F("brazo ENCIMA de la caja"), a, b, c.xc, c.yc)) return;
    Serial.println(F(">> ABRIR pinza")); pinzaA(PINZA_ABIERTA);
    if (!ensenarZ(F("BAJAR la cremallera hasta la caja"), -1, c.tBajarC)) return;
    if (!ensenarPinza(c.pinzaC)) return;
    if (!ensenarZ(F("SUBIR la cremallera con la caja"), +1, c.tSubirC)) return;
    int tr = i / 2;
    if (i % 2 == 1) { a = D.c[i - 1].xt; b = D.c[i - 1].yt; }        // misma torre que la caja anterior
    else { a = R_CUBO * cos(radians(ANG_TORRE[tr])); b = R_CUBO * sin(radians(ANG_TORRE[tr])); }
    if (!ensenarBrazo(F("brazo ENCIMA del punto (torre)"), a, b, c.xt, c.yt)) return;
    if (!ensenarZ(i % 2 ? F("BAJAR encima de la otra caja") : F("BAJAR hasta la mesa"), -1, c.tBajarT)) return;
    Serial.println(F(">> SOLTAR")); pinzaA(PINZA_ABIERTA);
    if (!ensenarZ(F("SUBIR la cremallera"), +1, c.tSubirT)) return;
  }
  Serial.println(F(">> CENTRAR")); brazoXY(130, 0);
  D.magia = MAGIA; D.dirZ = DIR_Z; EEPROM.put(0, D);
  Serial.println(F("\n*** GRABACION COMPLETA y GUARDADA en EEPROM ***"));
  ver();
  Serial.println(F("Escribe  go  para repetir todo solo."));
}

// ===== REPETIR =====
void go() {
  if (D.magia != MAGIA) { Serial.println(F("No hay datos grabados. Escribe  grabar")); return; }
  detener = false;
  Serial.println(F("\n========== REPETIR =========="));
  pinzaA(PINZA_ABIERTA); brazoXY(130, 0);
  Serial.println(F("subir")); zMover(+1, D.tSubirIni);
  for (int i = 0; i < N && !detener; i++) {
    Caja &c = D.c[i];
    Serial.print(F("--- caja ")); Serial.println(i + 1);
    brazoXY(c.xc, c.yc);
    pinzaA(PINZA_ABIERTA);
    zMover(-1, c.tBajarC);
    pinzaA(c.pinzaC);
    zMover(+1, c.tSubirC);
    brazoXY(c.xt, c.yt);
    zMover(-1, c.tBajarT);
    pinzaA(PINZA_ABIERTA);
    zMover(+1, c.tSubirT);
  }
  brazoXY(130, 0);
  Serial.println(detener ? F("Cortado con stop") : F("=== Listo ==="));
}

void ver() {
  if (D.magia != MAGIA) { Serial.println(F("(sin datos grabados)")); return; }
  Serial.println(F("\n===== DATOS GRABADOS (copiar y mandar a Claude) ====="));
  Serial.print(F("subir inicial ms = ")); Serial.println(D.tSubirIni);
  Serial.println(F("caja | Xcaja Ycaja (mm) | bajarC ms | pinza | subirC ms | Xtorre Ytorre (mm) | bajarT ms | subirT ms"));
  for (int i = 0; i < N; i++) {
    Caja &c = D.c[i];
    Serial.print(i + 1); Serial.print(F("    | ")); Serial.print(c.xc, 0); Serial.print(' '); Serial.print(c.yc, 0);
    Serial.print(F(" | ")); Serial.print(c.tBajarC); Serial.print(F(" | ")); Serial.print(c.pinzaC, 0);
    Serial.print(F(" | ")); Serial.print(c.tSubirC); Serial.print(F(" | ")); Serial.print(c.xt, 0); Serial.print(' '); Serial.print(c.yt, 0);
    Serial.print(F(" | ")); Serial.print(c.tBajarT); Serial.print(F(" | ")); Serial.println(c.tSubirT);
  }
  Serial.println(F("====================================================="));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  { unsigned long t = millis(); while (!Serial && millis() - t < 4000) {} }
  Serial.println(F("===== MINI SCARA - GRABAR Y REPETIR ====="));
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) { Serial.println(F("ERROR: el PCA no responde")); while (true) {} }
  pca.begin(); pca.setOscillatorFrequency(27000000); pca.setPWMFreq(50); delay(10);
  pulso(CH_Z, NEUTRO_Z); pulso(CH_MUN, 1500);
  aJ1 = 0; aJ2 = 0; pX = 130; pY = 0; pinza = PINZA_ABIERTA; aplicar();
  EEPROM.get(0, D);
  if (D.magia == MAGIA) { DIR_Z = D.dirZ; Serial.println(F("Hay datos grabados de antes:")); ver(); Serial.println(F("go = repetir · grabar = enseñar de nuevo")); }
  else Serial.println(F("Sin datos. Escribe  grabar  para empezar a enseñar."));
}

void loop() {
  tick();
  if (hayLinea) {
    hayLinea = false;
    if (!strcmp(linea, "grabar")) grabar();
    else if (!strcmp(linea, "go")) go();
    else if (!strcmp(linea, "ver")) ver();
    else Serial.println(F("Comandos: grabar · go · ver · stop"));
  }
  enter = false;
}
