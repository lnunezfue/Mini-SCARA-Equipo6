/*
  =========================================================================
   MINI SCARA · AJUSTES CAJAS 2, 3 Y 4 (4 CAJAS -> A y B)
   Leonardo + PCA9685 (0x40) · 115200 baudios
  =========================================================================
  Canales PCA9685:
    J1 = 0 | J2 = 5 | Pinza = 3 | Muñeca (360°) = 4 | Cremallera Z (360°) = 8

  Cambios clave:
    - Caja 2: pausa de 1.0 s justo antes de bajar/agarrar al llegar desde Punto A.
    - Cajas 3 y 4: subida de cremallera al DOBLE de tiempo (2x).
    - Caja 4: marcada como sin alcance util (evita forzar/zumbido de servos).

  Comandos por Serie (115200):
    go            -> ejecuta la secuencia completa
    next          -> avanza un solo paso (modo depuracion)
    rep           -> repite el ultimo paso
    stop          -> detiene todo y deja Z y muneca en neutro (1500 us)
    centrar       -> vuelve a (130.0, 0.0) suavemente
    pos           -> muestra posicion actual
    abrir / cerrar-> prueba manual de pinza
    subir [MS] / bajar [MS] -> prueba manual de cremallera
    mun US MS     -> ajusta giro de muneca (ej: mun 100 280)
    neutro US     -> ajusta neutro de muneca (ej: neutro 1500)
    tsub MS       -> tiempo base subir con caja (C3/C4 usan 2x)
    tbm MS        -> tiempo bajar a mesa
    tba MS        -> tiempo bajar para apilar encima
    zdir          -> invierte sentido de la cremallera Z
  =========================================================================
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// =================== CANALES Y CALIBRACIÓN ===================
const int CH_J1    = 0;
const int CH_J2    = 5;
const int CH_PINZA = 3;
const int CH_MUN   = 4;
const int CH_Z     = 8;

float CENTRO_J1 = 103.9;
float CENTRO_J2 = 102.3;

float PINZA_ABIERTA = 110.0;
float PINZA_CERRADA = 135.0;

// Cremallera Z (servo 360° en canal 8)
const int NEUTRO_Z = 1500;
const int VEL_Z    = 150;
int       DIR_Z    = 1;

// Tiempos activos de Z (ms)
unsigned long T_BAJAR_MESA     = 600UL;   // 2 x 300 ms
unsigned long T_BAJAR_APILAR   = 320UL;   // bajar para apoyar encima de la otra caja
unsigned long T_SUBIR_VACIO    = 1000UL;  // subir sin caja hasta tope
unsigned long T_SUBIR_CON_CAJA = 1300UL;  // subir con caja C1/C2 (C3/C4 usan el DOBLE = 2600 ms)
unsigned long T_SUBIR_DESDE_P2 = 750UL;   // subir vacio tras soltar nivel 2

// Pausa extra antes de agarrar Caja 2
const unsigned long PAUSA_ANTES_AGARRAR_C2_MS = 1000UL; // 1 segundo antes de agarrar Caja 2

// Muñeca J4 (servo 360° en canal 4): giro visible (~30-45°) y regreso exacto
int NEUTRO_MUN            = 1500;
int GIRO_MUN_US           = 100;
unsigned long GIRO_MUN_MS = 280UL;

// Pausas obligatorias de asentamiento
const unsigned long PAUSA_TRAS_BRAZO_MS = 1500UL;
const unsigned long PAUSA_TRAS_Z_MS     = 1400UL;
const unsigned long T_MOV_PINZA_MS      = 600UL;
const unsigned long PAUSA_TRAS_PINZA_MS = 1200UL;
const unsigned long PAUSA_TRAS_MUN_MS   = 1000UL;

// Geometría SCARA (mm)
const float L1    = 70.0;
const float L2    = 60.0;
const float LIM_J = 90.0;

// =================== COORDENADAS CALIBRADAS ===================
struct CoordXY {
  float x;
  float y;
  bool alcanzable;
};

const CoordXY CAJAS[4] = {
  {106.0f,  -26.0f, true},  // Caja 1
  { 91.0f,  -61.0f, true},  // Caja 2
  { 68.0f,  -84.0f, true},  // Caja 3
  { 29.5f, -111.6f, false}  // Caja 4: sin alcance real / no forzar servos
};

const CoordXY PTO_A = { 6.0f, 104.0f, true};
const CoordXY PTO_B = {62.0f,  79.0f, true};

// =================== PLAN DE MICRO-PASOS ===================
enum AccionPaso : uint8_t {
  ACT_ABRIR_PINZA = 0,
  ACT_CERRAR_PINZA,
  ACT_IR_XY,
  ACT_CENTRAR,
  ACT_PAUSA_1S,
  ACT_BAJAR_MESA,
  ACT_BAJAR_APILAR,
  ACT_SUBIR_VACIO,
  ACT_SUBIR_CON_CAJA,
  ACT_SUBIR_DOBLE_CAJA,
  ACT_SUBIR_DOBLE_VACIO,
  ACT_SUBIR_DESDE_P2,
  ACT_GIRAR_MUNECA_IDA,
  ACT_GIRAR_MUNECA_VUELTA,
  ACT_OMITIR_C4_SIN_ALCANCE
};

struct PasoSec {
  uint8_t numCaja;          // 1..4 o 0
  char destino;             // 'A', 'B', '-'
  AccionPaso accion;
  const __FlashStringHelper *desc;
  float x;
  float y;
  unsigned long tMovMs;
  int8_t dirMun;
};

const int MAX_PASOS = 60;
PasoSec pasos[MAX_PASOS];
int totalPasos = 0;
int idxPaso = 0;
int ultimoPaso = -1;

// =================== ESTADO ACTUAL ===================
float aJ1 = 0.0, aJ2 = 0.0;
float pX = L1 + L2, pY = 0.0;
float angPinza = 110.0;

char linea[64];
byte nl = 0;
bool hayLinea = false;
bool detener = false;

// =================== SERVOS ===================
void pulso(int canal, float us) {
  pca.setPWM(canal, 0, (int)(us * 4096.0 / 20000.0 + 0.5));
}

void angServo(int canal, float a) {
  a = constrain(a, 0.0, 180.0);
  pulso(canal, 500.0 + a * (1900.0 / 180.0));
}

void aplicarBrazo() {
  angServo(CH_J1, CENTRO_J1 + aJ1);
  angServo(CH_J2, CENTRO_J2 + aJ2);
}

void aplicarPinza(float a) {
  angPinza = constrain(a, 0.0, 180.0);
  angServo(CH_PINZA, angPinza);
}

void pararZ() {
  pulso(CH_Z, NEUTRO_Z);
}

void pararMuneca() {
  pulso(CH_MUN, NEUTRO_MUN);
}

// =================== CINEMÁTICA ===================
void fk(float j1Deg, float j2Deg, float &x, float &y) {
  float r1 = radians(j1Deg);
  float r2 = radians(j1Deg + j2Deg);
  x = L1 * cos(r1) + L2 * cos(r2);
  y = L1 * sin(r1) + L2 * sin(r2);
}

bool ik(float x, float y, float &j1Deg, float &j2Deg) {
  float c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  if (c2 > 1.0 && c2 < 1.003) c2 = 1.0;
  if (c2 < -1.0 || c2 > 1.0) return false;

  for (int s = 1; s >= -1; s -= 2) {
    float q2 = s * acos(c2);
    float q1 = atan2(y, x) - atan2(L2 * sin(q2), L1 + L2 * cos(q2));
    q1 = degrees(q1);
    q2 = degrees(q2);
    while (q1 >  180.0) q1 -= 360.0;
    while (q1 < -180.0) q1 += 360.0;
    if (fabs(q1) <= LIM_J && fabs(q2) <= LIM_J) {
      j1Deg = q1;
      j2Deg = q2;
      return true;
    }
  }
  return false;
}

// =================== SERIE Y TEMPORIZACIÓN ===================
void leerSerie() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      linea[nl] = '\0';
      if (nl > 0) {
        if (!strcmp(linea, "stop")) {
          detener = true;
          pararZ();
          pararMuneca();
          Serial.println(F("[STOP] Detenido. Z y muneca en neutro."));
        } else {
          hayLinea = true;
        }
      }
      nl = 0;
    } else if (nl < sizeof(linea) - 1) {
      linea[nl++] = c;
    }
  }
}

void tick20ms() {
  unsigned long t = millis();
  leerSerie();
  while (millis() - t < 20) {}
}

void esperarMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms && !detener) {
    tick20ms();
  }
}

void imprimirEstadoActual() {
  fk(aJ1, aJ2, pX, pY);
  bool cerrada = fabs(angPinza - PINZA_CERRADA) < fabs(angPinza - PINZA_ABIERTA);
  Serial.print(F("   Estado -> X=")); Serial.print(pX, 1);
  Serial.print(F(" mm, Y=")); Serial.print(pY, 1);
  Serial.print(F(" mm | J1=")); Serial.print(aJ1, 1);
  Serial.print(F(", J2=")); Serial.print(aJ2, 1);
  Serial.print(F(" | Pinza=")); Serial.print(angPinza, 0);
  Serial.println(cerrada ? F(" deg [CERRADA]") : F(" deg [ABIERTA]"));
}

// =================== MOVIMIENTO TEMPORIZADO ESTRICTO ===================
bool moverBrazoEnTiempo(float targetJ1, float targetJ2, unsigned long duracionMs) {
  targetJ1 = constrain(targetJ1, -LIM_J, LIM_J);
  targetJ2 = constrain(targetJ2, -LIM_J, LIM_J);

  float j1Ini = aJ1;
  float j2Ini = aJ2;
  float maxDelta = max(fabs(targetJ1 - j1Ini), fabs(targetJ2 - j2Ini));

  unsigned long minPorAngulo = (unsigned long)(maxDelta * 145.0f);
  if (duracionMs < minPorAngulo) duracionMs = minPorAngulo;
  if (duracionMs < 1500UL && maxDelta > 1.0f) duracionMs = 1500UL;

  Serial.print(F("   Moviendo brazo en "));
  Serial.print(duracionMs / 1000.0f, 1);
  Serial.print(F(" s + "));
  Serial.print(PAUSA_TRAS_BRAZO_MS / 1000.0f, 1);
  Serial.println(F(" s de pausa..."));

  unsigned long t0 = millis();
  while (!detener) {
    unsigned long elapsed = millis() - t0;
    if (elapsed >= duracionMs) break;
    float u = (float)elapsed / (float)duracionMs;
    float s = 0.5f * (1.0f - cos(PI * u));
    aJ1 = j1Ini + (targetJ1 - j1Ini) * s;
    aJ2 = j2Ini + (targetJ2 - j2Ini) * s;
    aplicarBrazo();
    tick20ms();
  }

  if (!detener) {
    aJ1 = targetJ1;
    aJ2 = targetJ2;
    aplicarBrazo();
    esperarMs(PAUSA_TRAS_BRAZO_MS);
  }

  fk(aJ1, aJ2, pX, pY);
  return !detener;
}

bool moverXYEnTiempo(float x, float y, unsigned long duracionMs) {
  float j1Dest, j2Dest;
  if (!ik(x, y, j1Dest, j2Dest)) {
    Serial.print(F("ERROR: Punto fuera de alcance -> X=")); Serial.print(x, 1);
    Serial.print(F(", Y=")); Serial.println(y, 1);
    return false;
  }
  return moverBrazoEnTiempo(j1Dest, j2Dest, duracionMs);
}

bool moverPinzaConTiempo(float destinoAng) {
  destinoAng = constrain(destinoAng, 0.0, 180.0);
  float pIni = angPinza;

  unsigned long t0 = millis();
  while (!detener) {
    unsigned long elapsed = millis() - t0;
    if (elapsed >= T_MOV_PINZA_MS) break;
    float u = (float)elapsed / (float)T_MOV_PINZA_MS;
    aplicarPinza(pIni + (destinoAng - pIni) * u);
    tick20ms();
  }

  if (!detener) {
    aplicarPinza(destinoAng);
    esperarMs(PAUSA_TRAS_PINZA_MS);
  }
  return !detener;
}

// dir: -1 = bajar, +1 = subir
bool moverZConTiempo(int dir, unsigned long msActivo) {
  if (detener) return false;
  if (msActivo > 0) {
    float us = NEUTRO_Z + (float)dir * (float)DIR_Z * (float)VEL_Z;
    pulso(CH_Z, us);
    esperarMs(msActivo);
    pararZ();
  }
  if (!detener) {
    esperarMs(PAUSA_TRAS_Z_MS);
  }
  return !detener;
}

bool girarMunecaConTiempo(int dir) {
  if (detener) return false;
  if (GIRO_MUN_MS > 0) {
    pulso(CH_MUN, NEUTRO_MUN + (float)dir * (float)GIRO_MUN_US);
    esperarMs(GIRO_MUN_MS);
    pararMuneca();
  }
  if (!detener) {
    esperarMs(PAUSA_TRAS_MUN_MS);
  }
  return !detener;
}

// =================== CONSTRUCCIÓN DE LA SECUENCIA ===================
void agregarBloqueCaja(
  uint8_t idxCaja,
  const CoordXY &dest,
  char letraDest,
  bool apilada,
  unsigned long tIrCajaMs,
  unsigned long tIrDestMs
) {
  const CoordXY &c = CAJAS[idxCaja];
  uint8_t numC = idxCaja + 1;
  int8_t dirG = (idxCaja % 2 == 0) ? +1 : -1;
  bool esC3oC4 = (idxCaja >= 2);

  // Caja 4: no tiene alcance sin forzar/hacer sonar los servos
  if (!c.alcanzable) {
    pasos[totalPasos++] = {numC, letraDest, ACT_OMITIR_C4_SIN_ALCANCE,
      F("Caja 4 sin alcance util: omitida sin forzar servos"), c.x, c.y, 0UL, 0};
    return;
  }

  pasos[totalPasos++] = {numC, letraDest, ACT_ABRIR_PINZA,
    F("Abrir pinza"), c.x, c.y, 0UL, 0};

  pasos[totalPasos++] = {numC, letraDest, ACT_IR_XY,
    F("Ir hacia posicion de la caja"), c.x, c.y, tIrCajaMs, 0};

  // Requerimiento: en Caja 2 (trayecto desde Punto A hacia Caja 2), detenerse 1 s antes de agarrar
  if (idxCaja == 1) {
    pasos[totalPasos++] = {numC, letraDest, ACT_PAUSA_1S,
      F("Pausa de 1 s antes de agarrar Caja 2"), c.x, c.y, 0UL, 0};
  }

  pasos[totalPasos++] = {numC, letraDest, ACT_BAJAR_MESA,
    F("Bajar cremallera hasta la caja"), c.x, c.y, 0UL, 0};

  pasos[totalPasos++] = {numC, letraDest, ACT_CERRAR_PINZA,
    F("Cerrar pinza para sujetar la caja"), c.x, c.y, 0UL, 0};

  // Requerimiento: en cajas 3 y 4 subir la cremallera el DOBLE
  pasos[totalPasos++] = {numC, letraDest,
    esC3oC4 ? ACT_SUBIR_DOBLE_CAJA : ACT_SUBIR_CON_CAJA,
    esC3oC4 ? F("Subir cremallera al DOBLE con la caja") : F("Subir cremallera al tope con la caja"),
    c.x, c.y, 0UL, 0};

  pasos[totalPasos++] = {numC, letraDest, ACT_GIRAR_MUNECA_IDA,
    F("Girar muneca con la caja arriba"), c.x, c.y, 0UL, dirG};

  pasos[totalPasos++] = {numC, letraDest, ACT_IR_XY,
    apilada ? F("Llevar a destino (nivel 2 - encima)") : F("Llevar a destino (nivel 1 - base)"),
    dest.x, dest.y, tIrDestMs, 0};

  pasos[totalPasos++] = {numC, letraDest, ACT_GIRAR_MUNECA_VUELTA,
    F("Regresar muneca a posicion inicial antes de bajar"), dest.x, dest.y, 0UL, (int8_t)(-dirG)};

  pasos[totalPasos++] = {numC, letraDest,
    apilada ? ACT_BAJAR_APILAR : ACT_BAJAR_MESA,
    apilada ? F("Bajar cremallera sobre caja inferior") : F("Bajar cremallera hasta la base"),
    dest.x, dest.y, 0UL, 0};

  pasos[totalPasos++] = {numC, letraDest, ACT_ABRIR_PINZA,
    F("Abrir pinza para soltar caja"), dest.x, dest.y, 0UL, 0};

  pasos[totalPasos++] = {numC, letraDest,
    esC3oC4 ? ACT_SUBIR_DOBLE_VACIO : (apilada ? ACT_SUBIR_DESDE_P2 : ACT_SUBIR_VACIO),
    esC3oC4 ? F("Subir cremallera al DOBLE tras soltar") : F("Subir cremallera al tope tras soltar"),
    dest.x, dest.y, 0UL, 0};
}

void construirSecuencia() {
  totalPasos = 0;
  idxPaso = 0;
  ultimoPaso = -1;

  pasos[totalPasos++] = {0, '-', ACT_SUBIR_VACIO,
    F("Subir cremallera al tope inicial"), 130.0f, 0.0f, 0UL, 0};

  agregarBloqueCaja(0, PTO_A, 'A', false,  8500UL, 12500UL); // Caja 1 -> Punto A (base)
  agregarBloqueCaja(1, PTO_A, 'A', true,  16500UL, 16500UL); // Caja 2 -> Punto A (encima) + pausa 1 s antes de agarrar
  agregarBloqueCaja(2, PTO_B, 'B', false, 19000UL, 14000UL); // Caja 3 -> Punto B (base) + subida Z al doble
  agregarBloqueCaja(3, PTO_B, 'B', true,  19000UL, 19000UL); // Caja 4 -> sin alcance (se omite sin forzar)

  pasos[totalPasos++] = {0, '-', ACT_CENTRAR,
    F("Volver al centro (fin de secuencia)"), 130.0f, 0.0f, 10000UL, 0};
}

bool ejecutarPaso(int pIdx) {
  if (pIdx < 0 || pIdx >= totalPasos) return false;
  detener = false;
  pararZ();
  pararMuneca();

  const PasoSec &ps = pasos[pIdx];
  Serial.println(F("------------------------------------------------------------"));
  Serial.print(F(">> Paso ")); Serial.print(pIdx + 1); Serial.print('/'); Serial.print(totalPasos);
  if (ps.numCaja > 0) {
    Serial.print(F(" | Caja ")); Serial.print(ps.numCaja);
    Serial.print(F(" -> ")); Serial.print(ps.destino);
  }
  Serial.print(F(" | ")); Serial.println(ps.desc);

  unsigned long tIni = millis();
  bool ok = true;

  switch (ps.accion) {
    case ACT_ABRIR_PINZA:
      ok = moverPinzaConTiempo(PINZA_ABIERTA);
      break;
    case ACT_CERRAR_PINZA:
      ok = moverPinzaConTiempo(PINZA_CERRADA);
      break;
    case ACT_IR_XY:
      ok = moverXYEnTiempo(ps.x, ps.y, ps.tMovMs);
      break;
    case ACT_CENTRAR:
      ok = moverBrazoEnTiempo(0.0f, 0.0f, ps.tMovMs);
      break;
    case ACT_PAUSA_1S:
      Serial.print(F("   Pausa de ")); Serial.print(PAUSA_ANTES_AGARRAR_C2_MS / 1000.0f, 1);
      Serial.println(F(" s antes de agarrar..."));
      esperarMs(PAUSA_ANTES_AGARRAR_C2_MS);
      ok = !detener;
      break;
    case ACT_BAJAR_MESA:
      ok = moverZConTiempo(-1, T_BAJAR_MESA);
      break;
    case ACT_BAJAR_APILAR:
      ok = moverZConTiempo(-1, T_BAJAR_APILAR);
      break;
    case ACT_SUBIR_VACIO:
      ok = moverZConTiempo(+1, T_SUBIR_VACIO);
      break;
    case ACT_SUBIR_CON_CAJA:
      ok = moverZConTiempo(+1, T_SUBIR_CON_CAJA);
      break;
    case ACT_SUBIR_DOBLE_CAJA:
      ok = moverZConTiempo(+1, T_SUBIR_CON_CAJA * 2UL);
      break;
    case ACT_SUBIR_DOBLE_VACIO:
      ok = moverZConTiempo(+1, T_SUBIR_VACIO * 2UL);
      break;
    case ACT_SUBIR_DESDE_P2:
      ok = moverZConTiempo(+1, T_SUBIR_DESDE_P2);
      break;
    case ACT_GIRAR_MUNECA_IDA:
    case ACT_GIRAR_MUNECA_VUELTA:
      ok = girarMunecaConTiempo(ps.dirMun);
      break;
    case ACT_OMITIR_C4_SIN_ALCANCE:
      Serial.print(F("   AVISO: Caja 4 (X=")); Serial.print(ps.x, 1);
      Serial.print(F(", Y=")); Serial.print(ps.y, 1);
      Serial.println(F(") fuera de alcance sin forzar servos; se omite el agarre."));
      ok = !detener;
      break;
  }

  if (!ok) {
    Serial.println(F("   [DETENIDO] Secuencia interrumpida."));
    imprimirEstadoActual();
    return false;
  }

  ultimoPaso = pIdx;
  Serial.print(F("   Completado en ")); Serial.print((millis() - tIni) / 1000.0f, 1); Serial.println(F(" s"));
  imprimirEstadoActual();
  return true;
}

// =================== EJECUCIÓN AUTOMÁTICA ('go') Y PASO A PASO ('next') ===================
void ejecutarSimulacionCompleta() {
  detener = false;
  construirSecuencia();
  unsigned long tTotal = millis();

  Serial.println(F("\n============================================================"));
  Serial.println(F(" INICIO SIMULACION: C1->A, C2->A(pausa 1s), C3->B(Z 2x), C4 omitida"));
  Serial.println(F("============================================================"));

  for (int i = 0; i < totalPasos; i++) {
    idxPaso = i;
    if (!ejecutarPaso(i)) return;
  }
  idxPaso = totalPasos;

  Serial.println(F("\n============================================================"));
  Serial.print(F(" SIMULACION COMPLETA OK en "));
  Serial.print((millis() - tTotal) / 1000.0f, 1);
  Serial.println(F(" s"));
  Serial.println(F("============================================================\n"));
}

void avanzarNext() {
  if (idxPaso >= totalPasos) {
    construirSecuencia();
  }
  if (ejecutarPaso(idxPaso)) {
    idxPaso++;
    if (idxPaso < totalPasos) {
      Serial.print(F("   Siguiente -> paso ")); Serial.print(idxPaso + 1);
      Serial.print('/'); Serial.print(totalPasos);
      Serial.print(F(" (")); Serial.print(pasos[idxPaso].desc); Serial.println(F(")"));
    } else {
      Serial.println(F("=== SECUENCIA COMPLETADA ==="));
    }
  }
}

void repetirUltimo() {
  if (ultimoPaso < 0) {
    Serial.println(F("Aun no ejecutaste ningun paso."));
    return;
  }
  ejecutarPaso(ultimoPaso);
}

void centrarSeguro() {
  detener = false;
  pararZ();
  pararMuneca();
  Serial.println(F(">> Centrando en X=130.0, Y=0.0..."));
  moverBrazoEnTiempo(0.0f, 0.0f, 8000UL);
  imprimirEstadoActual();
}

// =================== COMANDOS SERIE ===================
void procesarComando(char *cmd) {
  while (*cmd == ' ') cmd++;
  if (*cmd == '\0') return;

  if (!strcmp(cmd, "go") || !strcmp(cmd, "sim") || !strcmp(cmd, "start")) {
    ejecutarSimulacionCompleta();
  } else if (!strcmp(cmd, "next") || !strcmp(cmd, "n")) {
    avanzarNext();
  } else if (!strcmp(cmd, "rep") || !strcmp(cmd, "r")) {
    repetirUltimo();
  } else if (!strcmp(cmd, "centrar") || !strcmp(cmd, "centro") || !strcmp(cmd, "home")) {
    centrarSeguro();
  } else if (!strcmp(cmd, "pos") || !strcmp(cmd, "estado")) {
    imprimirEstadoActual();
  } else if (!strcmp(cmd, "abrir")) {
    detener = false;
    moverPinzaConTiempo(PINZA_ABIERTA);
    imprimirEstadoActual();
  } else if (!strcmp(cmd, "cerrar")) {
    detener = false;
    moverPinzaConTiempo(PINZA_CERRADA);
    imprimirEstadoActual();
  } else if (!strncmp(cmd, "subir", 5)) {
    detener = false;
    unsigned long ms = (cmd[5] == ' ' && atol(cmd + 6) > 0) ? (unsigned long)atol(cmd + 6) : T_SUBIR_VACIO;
    moverZConTiempo(+1, ms);
  } else if (!strncmp(cmd, "bajar", 5)) {
    detener = false;
    unsigned long ms = (cmd[5] == ' ' && atol(cmd + 6) > 0) ? (unsigned long)atol(cmd + 6) : T_BAJAR_MESA;
    moverZConTiempo(-1, ms);
  } else if (!strncmp(cmd, "tsub ", 5)) {
    T_SUBIR_CON_CAJA = (unsigned long)atol(cmd + 5);
    Serial.print(F("T_SUBIR_CON_CAJA = ")); Serial.print(T_SUBIR_CON_CAJA);
    Serial.print(F(" ms (C3/C4 = ")); Serial.print(T_SUBIR_CON_CAJA * 2UL); Serial.println(F(" ms)"));
  } else if (!strncmp(cmd, "tbm ", 4)) {
    T_BAJAR_MESA = (unsigned long)atol(cmd + 4);
    Serial.print(F("T_BAJAR_MESA = ")); Serial.print(T_BAJAR_MESA); Serial.println(F(" ms"));
  } else if (!strncmp(cmd, "tba ", 4)) {
    T_BAJAR_APILAR = (unsigned long)atol(cmd + 4);
    Serial.print(F("T_BAJAR_APILAR = ")); Serial.print(T_BAJAR_APILAR); Serial.println(F(" ms"));
  } else if (!strcmp(cmd, "zdir")) {
    DIR_Z = -DIR_Z;
    Serial.print(F("DIR_Z = ")); Serial.println(DIR_Z);
  } else if (!strncmp(cmd, "neutro ", 7)) {
    NEUTRO_MUN = atoi(cmd + 7);
    pararMuneca();
    Serial.print(F("NEUTRO_MUN = ")); Serial.println(NEUTRO_MUN);
  } else if (!strncmp(cmd, "mun ", 4)) {
    char *p1 = strtok(cmd + 4, " ");
    char *p2 = strtok(NULL, " ");
    if (p1) GIRO_MUN_US = atoi(p1);
    if (p2) GIRO_MUN_MS = (unsigned long)atol(p2);
    Serial.print(F("Muneca: ")); Serial.print(GIRO_MUN_US);
    Serial.print(F(" us por ")); Serial.print(GIRO_MUN_MS); Serial.println(F(" ms"));
  } else {
    Serial.println(F("Comandos: go · next · rep · stop · centrar · pos · abrir · cerrar · subir [MS] · bajar [MS] · mun US MS · neutro US · tsub MS · tbm MS · tba MS · zdir"));
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  { unsigned long t = millis(); while (!Serial && millis() - t < 4000) {} }

  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: PCA9685 no responde en 0x40"));
    while (true) {}
  }

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);

  pararZ();
  pararMuneca();
  aplicarPinza(PINZA_ABIERTA);

  aJ1 = 0.0;
  aJ2 = 0.0;
  fk(aJ1, aJ2, pX, pY);
  aplicarBrazo();

  construirSecuencia();
  Serial.println(F("===== MINI SCARA · CAJAS 2, 3 Y 4 AJUSTADAS ====="));
  Serial.println(F("Escribe 'go' para ejecutar todo, o 'next' paso a paso."));
}

void loop() {
  tick20ms();
  if (hayLinea) {
    hayLinea = false;
    procesarComando(linea);
  }
}

