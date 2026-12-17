---
title: "Mini SCARA v2 · Documento de referencia del proyecto"
subtitle: "Equipo 6 · estado al 6 de diciembre de 2026"
---

![Modelo 3D del Mini SCARA v2 (render del ensamble).](img/hero.png){width=55%}

**Equipo 6:** Sebastian Tomas Linares Liendo, Luis Sebastian Nuñez Fuentes, Hayner Rivero Flores, Reynaldo Vilca Zurita.

> **Importante.** Los valores de masa, inercia, fricción y la respuesta del PID son **estimados o simulados**, no medidos en el robot real. En el informe deben ir con esa etiqueta.

# 1. Contexto del proyecto

**Qué es.** Un robot tipo **SCARA** pequeño, inspirado en los paletizadores Epson, impreso en 3D (PLA, Bambu Lab X1 Carbon). Toma cubos de 20 mm y los lleva a otra posición.

**Requisitos del profesor.**

- Mínimo **4 grados de libertad sin contar la pinza**.
- **Cinemática inversa**.
- **Control PID**.
- La demostración debe ser **automática**: nadie toca el robot mientras trabaja.

**Configuración RRPR + pinza.**

- **J1**: giro del hombro (base).
- **J2**: giro del codo.
- **Z**: sube y baja con piñón y cremallera.
- **J4**: giro de la muñeca.
- **Pinza**: abre y cierra.

**Cómo se cumple cada requisito.**

| Requisito | Cómo está resuelto |
|---|---|
| 4 GDL + pinza | J1, J2, Z y J4, más la pinza |
| Cinemática inversa | El Arduino calcula J1 y J2 para cada punto (X, Y) de la mesa (sección 3.3) |
| PID | **PID sobre un modelo**: cada articulación se simula como motor con inercia y fricción. El PID controla ese modelo y su salida mueve el servo. Los servos no tienen un sensor que podamos leer, por eso se declara **simulado** |
| Automático | Al prender o presionar RESET, el robot hace la secuencia solo e imprime un registro de cada paso en el Monitor serie |

**Historia y decisiones importantes.**

1. **Electrónica.** Primero se usó un ESP32. Luego Arduino UNO con PCA9685. Ahora se usa **Arduino Leonardo con PCA9685**.
2. **Servos.**
   - Los primeros 5 servos eran de **360° (rotación continua)**. No sirven para ir a un ángulo, así que se compraron servos de **180°**.
   - Al reordenar cables, el servo de la **muñeca J4 se quemó** por un conector mal puesto. Se reemplazó por uno de **360°**, que gira por tiempo; en la demo gira hacia un lado al agarrar y al revés al soltar.
3. **Potenciómetros.** Se compraron 5 B10K. El PID real (con un potenciómetro en cada articulación) necesitaba imprimir más piezas y no había tiempo. Se eligió el **PID sobre modelo**, y las perillas quedaron para un **modo manual** opcional.
4. **Eje Z.** Por ahora la **cremallera se cae**: el piñón no la sostiene. Se dejó **fija a mano** a la altura de agarre, con el programa `scara_mover_sin_z`. Sin Z el robot **arrastra** los cubos en vez de levantarlos y apilarlos.

**Estado actual.**

- El robot mueve **2 cubos (1 → A y 2 → B)** solo, con cinemática inversa, PID sobre modelo, movimientos suaves y registro.
- La versión con Z, que apila, está lista en `scara_apilar_360` para cuando la cremallera funcione.

# 2. Modelo 3D

Carpeta **`1_modelo_3D/`**:

- `piezas_para_imprimir/`: los STL finales, piezas 01 a 12.
- `ensamble/ensamble_completo.glb`: el robot armado con colores. Se abre con el Visor 3D de Windows o arrastrándolo a <https://gltf-viewer.donmccurdy.com>.
- `ensamble/ensamble_completo.stl`: el mismo ensamble en un solo archivo.
- `ensamble/piezas_en_posicion/`: cada pieza y servo ya ubicados en el ensamble.
- `opcional_sensores_no_usados/`: piezas 13 a 21, soportes de potenciómetros para un PID real. **No se usan.**
- `scara_cad_fuente.py`: el script que genera todas las piezas; es la fuente del diseño.

**Impresión:** PLA, capa 0,2 mm, 3 paredes, relleno 20 % gyroid, sin soportes. Piñón y cremallera mejor a 0,12 mm.

| N.º | Pieza | Medidas (mm) | Volumen (cm³) | Masa estimada (g)\* |
|---|---|---|---|---|
| 01 | Base (naranja) | 94 × 72 × 156 | 127,3 | ≈ 87 |
| 02 | Torre (naranja, se pega a la base) | 24 × 56 × 43 | 16,9 | ≈ 12 |
| 03 | Brazo 1 (L1 = 70 mm) | 116 × 46 × 29 | 42,9 | ≈ 29 |
| 04 | Brazo 2 (L2 = 60 mm, aloja el servo Z) | 95 × 59 × 54 | 61,6 | ≈ 42 |
| 05 | Tapa del brazo 2 **v2.4** | 95 × 59 × 11 | 14,2 | ≈ 10 |
| 06 | Piñón Z (módulo 1, 44 dientes) | Ø46 × 6 | 7,7 | ≈ 5 |
| 07 | Cremallera Z | 13,6 × 165 × 7 | 9,8 | ≈ 7 |
| 08 | Cuerpo de la pinza | 57 × 52 × 15,5 | 16,2 | ≈ 11 |
| 09 | Dedo móvil de la pinza | 13,8 × 38,8 × 6 | 2,2 | ≈ 2 |
| 10 | Cubo de 20 mm (imprimir varios) | 20 × 20 × 20 | 8,0 | ≈ 5 |
| 11 | Muñeca J4 (v2.3) | 39 × 18 × 46 | 7,7 | ≈ 5 |
| 12 | Elevador de base (solo con la base v1) | 114 × 106 × 46 | 59,8 | ≈ 41 |

\*Masa estimada = volumen × 1,24 g/cm³ × 0,55, que es el factor aproximado para 3 paredes y 20 % de relleno.

**Versiones.**

- **v2**: se agregó la muñeca J4, para llegar a 4 GDL.
- **v2.1**: el agujero del brazo 2 atraviesa, para acceder al tornillo del piñón.
- **Cremallera de 165 mm**: se alargó porque la pinza no llegaba a la mesa.
- **Muñeca v2.3**: hueco del servo más grande.
- **Tapa v2.4**: holgura de 0,45 mm, esquinas redondeadas y chaflán, porque no encajaba.

# 3. Cálculos y estimaciones

## 3.1 Geometría

| Dato | Valor |
|---|---|
| L1 (J1 → J2) | 70 mm |
| L2 (J2 → eje Z) | 60 mm |
| Límites de J1 y J2 | ±90° |
| Alcance mínimo, con J2 = ±90° | $\sqrt{70^2+60^2} = 92{,}2$ mm |
| Alcance máximo, con J2 = 0° | 70 + 60 = 130 mm |
| Zona de trabajo | Anillo de **92 a 130 mm** alrededor del eje J1; a 118 mm se llega entre −112,8° y +112,8° |
| Piñón Z | r = 22 mm → $22 \cdot \pi/180 = 0{,}384$ mm por grado de servo |
| Recorrido Z | servo de 0° a 115° → 115 × 0,384 ≈ **44 mm** |

## 3.2 Tabla Denavit–Hartenberg y cinemática directa

Todos los ejes z son verticales, como en un SCARA. q3 es la altura de la punta de la pinza.

| i | θᵢ | dᵢ | aᵢ | αᵢ |
|---|---|---|---|---|
| 1 | q1 | 0 | 70 mm | 0 |
| 2 | q2 | 0 | 60 mm | 0 |
| 3 | 0 | q3 (Z) | 0 | 0 |
| 4 | q4 | 0 | 0 | 0 |

$$x = L_1\cos q_1 + L_2\cos(q_1+q_2), \qquad y = L_1\sin q_1 + L_2\sin(q_1+q_2), \qquad z = q_3, \qquad \varphi = q_1+q_2+q_4$$

## 3.3 Cinemática inversa (la que usa el Arduino)

$$c_2 = \frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2}, \qquad q_2 = \pm\arccos(c_2)$$

$$q_1 = \operatorname{atan2}(y,x) - \operatorname{atan2}\!\big(L_2\sin q_2,\; L_1+L_2\cos q_2\big), \qquad q_4 = \varphi - q_1 - q_2$$

- Si $|c_2| > 1$, el punto está fuera de alcance y el programa lo registra como error.
- De las dos soluciones (codo a un lado o al otro), el programa elige la primera que deja J1 y J2 dentro de ±90°.
- El ángulo que se manda al servo es: calibración + ángulo de la cinemática inversa.

**Ejemplo con los puntos reales de la plantilla** (todos a r = 118 mm, así que $c_2 = 0{,}6457$):

| Punto | Ángulo | X (mm) | Y (mm) | q1 | q2 | Servo J1 | Servo J2 |
|---|---|---|---|---|---|---|---|
| Cubo 1 | −15° | 114,0 | −30,5 | −37,8° | 49,8° | 66,1° | 152,1° |
| Cubo 2 | −33° | 99,0 | −64,3 | −55,8° | 49,8° | 48,1° | 152,1° |
| Cubo 3 | −51° | 74,3 | −91,7 | −73,8° | 49,8° | 30,1° | 152,1° |
| Cubo 4 | −69° | 42,3 | −110,2 | −46,2° | −49,8° | 57,7° | 52,5° |
| Lugar A | 70° | 40,4 | 110,9 | 47,2° | 49,8° | 151,1° | 152,1° |
| Lugar B | 45° | 83,4 | 83,4 | 22,2° | 49,8° | 126,1° | 152,1° |
| Lugar C | 20° | 110,9 | 40,4 | −2,8° | 49,8° | 101,1° | 152,1° |
| Lugar D | 0° | 118,0 | 0,0 | −22,8° | 49,8° | 81,1° | 152,1° |

En el cubo 4 el codo cambia de lado, porque con el otro codo J1 pasaría de −90°.

## 3.4 Calibración medida en el robot

| Servo | Canal PCA | Valor |
|---|---|---|
| J1 recto | 0 | 103,9° |
| J2 recto | 1 | 102,3° |
| Z | 2 | Límites de 0° a 115° de servo |
| Pinza | 3 | Abierta 70°, cerrada 99° (falta confirmar el apriete) |
| J4 (ahora servo de 360°) | 4 | Neutro 1500 µs = quieto; gira ±100 µs durante 0,9 s |

**Señal del servo:** pulso = 500 + ángulo × 1900/180 µs. El PCA9685 trabaja a 50 Hz, con ticks = µs × 4096 / 20000.

## 3.5 Dinámica (estimada)

Modelo por articulación que usa el programa. Los valores son **estimados a partir del CAD**, no medidos.

$$J\,\ddot\theta = \tau - b\,\dot\theta \quad (\text{J1, J2}), \qquad m\,\ddot z = F - b\,\dot z - m g \quad (\text{Z})$$

| Eje | Inercia o masa | Fricción b | Límite de par o fuerza |
|---|---|---|---|
| J1 (MG90S) | 1,3 × 10⁻³ kg·m² | 2,0 × 10⁻³ | 0,21 N·m |
| J2 (SG90) | 2,5 × 10⁻⁴ kg·m² | 5,0 × 10⁻⁴ | 0,18 N·m |
| Z (MG90S) | 0,052 kg en movimiento | 0,10 | 9,5 N |

- **La gravedad solo carga el eje Z:** $mg = 0{,}052 \cdot 9{,}81 = 0{,}51$ N.
- En el servo eso es $0{,}51 \cdot 0{,}022 = 0{,}0113$ N·m, alrededor del **5 % del par del MG90S**. Sobra fuerza, así que la cremallera que se cae no es por falta de fuerza del servo, sino porque el **piñón no engrana**.
- El informe de dinámica tiene el modelo completo: Jacobianos de los centros de masa, M(q), Christoffel y G(q), con trayectorias quínticas.

## 3.6 Control PID (sobre el modelo, simulado)

$$u = K_p e + K_i \int e\,dt - K_d\,\dot{y}$$

- La parte derivativa usa la **velocidad medida** y no la del error, para evitar golpes cuando cambia la referencia.
- Tiene **anti-windup**: si la salida se satura, el integral deja de acumular.
- La salida está limitada al par o la fuerza máxima del servo.
- **Movimiento suave:** la referencia avanza en rampa a **30°/s** en J1 y J2, y a **15 mm/s** en Z.

| Eje | Kp | Ki | Kd |
|---|---|---|---|
| J1 | 0,083 | 0,005 | 0,0126 |
| J2 | 0,016 | 0,001 | 0,0023 |
| Z | 20,8 | 60,0 | 1,36 |

**Respuesta simulada** (paso de 5 ms; criterio de asentamiento del 2 %):

| Prueba | Sobrepico | Tiempo de subida (90 %) | Asentamiento |
|---|---|---|---|
| J1, escalón de 30° | 5,2 % | 0,33 s | 0,82 s |
| J2, escalón de 30° | 5,3 % | 0,33 s | 0,83 s |
| Z, escalón de 20 mm | 21,8 % | 0,11 s | 0,81 s |
| J1, rampa de 30°/s hasta 30° (lo que usa el robot) | 2,2 % | 1,07 s | 1,49 s |
| Z, rampa de 15 mm/s hasta 20 mm | 5,0 % | 1,20 s | 1,70 s |

**Por qué hace falta Ki en Z:** solo con P, el peso deja un error permanente de $mg/K_p = 0{,}51/20{,}8 = 0{,}0245$ m (**24,5 mm**). El integral lo elimina.

Desde el Monitor serie, el comando `esc j1 30` da la curva en CSV para graficarla en el informe.

# 4. Esquema de ensamble

Carpeta **`2_ensamble_y_cableado/`**:

- **`Manual_Mini_SCARA_montaje_y_cableado.pdf`**: 19 páginas con los pasos mecánicos e imágenes 3D. Su parte eléctrica es de la versión con UNO; la conexión vigente es la de esta sección.
- **`diagrama_final_180`** y **`diagrama_protoboard`**: el circuito actual.
- **`donde_va_cada_servo.png`**: los canales sobre una foto del PCA.

**Orden mecánico resumido.**

1. Base y torre pegadas, servo J1 adentro.
2. Brazo 1 al horn de J1 con tornillo M2×16 y arandela, desde arriba.
3. Servo J2 en el brazo 1. Brazo 2 al horn de J2 con M2×10 y arandela, desde adentro.
4. Servo Z en el brazo 2, piñón atornillado a su eje y cremallera en su guía.
5. Tapa v2.4.
6. Muñeca J4 al extremo de la cremallera, y la pinza con su servo.

**Tornillos.**

- **Horns:** M2×6.
- **Orejas de los servos:** M2×8.
- **Base a la madera:** M3. El largo es el grosor de la madera más 10 mm; si no se llega desde abajo, tornillo para madera.

**Conexiones eléctricas.**

| Desde | Hasta |
|---|---|
| Leonardo **D2 (SDA)** / **D3 (SCL)** | PCA9685 SDA / SCL |
| Leonardo **5V** / **GND** | PCA9685 VCC / GND (header izquierdo) |
| Fuente **5 V 5 A** | **Solo** a la bornera verde del PCA (V+ y GND) |
| PCA VCC / GND (header derecho) | Rieles + / − de la protoboard |
| Perillas B10K, solo para el modo manual | Extremos a los rieles; centro a A0 a A4, con un cerámico 104 del centro a GND |

**Servos en el PCA:** canal **0 = J1**, **1 = J2**, **2 = Z**, **3 = pinza**, **4 = muñeca J4**.

- El canal 0 es el que está junto al condensador.
- En cada conector, el **marrón va al borde (GND)**, el rojo al medio (V+) y el amarillo o naranja hacia adentro (señal).
- **Revisar el orden antes de prender:** un conector al revés fue lo que quemó el servo de la muñeca.

![Circuito actual: Leonardo + PCA9685 + 5 servos + perillas.](img/diagrama_final_180.png){width=95%}

![Protoboard: cada perilla en 3 columnas, con su 104 y su cable al pin analógico.](img/diagrama_protoboard.png){width=95%}

![Plantilla 1:1 de la versión sin Z: cubos 1 a 4 y lugares A a D.](img/plantilla_sin_z.png){width=80%}

**Ubicación en la mesa.**

- Imprimir la plantilla (`4_plantillas/`) en **A4 horizontal al 100 %**, y comprobar que la barra mida 100 mm.
- Poner la base del robot encima de la silueta naranja.
- Todos los puntos están a **118 mm** del eje J1.

# 5. Materiales disponibles

| Material | Cantidad | Estado |
|---|---|---|
| Arduino Leonardo + cable USB | 1 | Funciona; se programa desde la laptop (COM6) |
| Módulo PCA9685 (16 canales, trae condensador) | 1 | Funciona |
| Fuente AJV 5 V 5 A | 1 | Funciona; va solo al PCA |
| Servo MG90S (J1) | 1 | Funciona |
| Servo MG90S (Z) | 1 | **Por revisar**: no movió la cremallera y el piñón no la sostiene |
| Servo SG90 (J2) | 1 | Funciona |
| Servo SG90 (pinza) | 1 | Funciona; falta confirmar el ángulo de cierre |
| Servo SG90 180° (muñeca J4) | 1 | **Quemado** |
| Servos de 360° (rotación continua, los originales) | Varios | 1 en la muñeca; el resto de repuesto (solo giran por tiempo) |
| Potenciómetros B10K | 5 | En la protoboard (modo manual) |
| Condensadores cerámicos 104 | Al menos 5 | Uno por perilla |
| Condensadores electrolíticos | 2 | No hacen falta, porque el PCA ya trae uno |
| Protoboard y cables dupont | 1 | Hay que ordenarlos y tapar la protoboard |
| Tornillos M2 autorroscantes (6, 8, 10 y 16 mm) y arandelas | Varios | En uso |
| Tablero de madera gruesa | 1 | Base del robot (recomendada) |
| Mayólica | 1 | Opcional, como peso debajo de la madera |
| Cubos impresos de 20 mm | 4 | Listos |
| Piezas impresas 01 a 11 | 1 juego | Armadas; tapa v2.4 |
| Impresora 3D | — | **No disponible por ahora** |

# 6. Código (carpeta `3_codigo_arduino/`)

Todos necesitan la librería **Adafruit PWM Servo Driver**. El Monitor serie va a **115200**.

| Programa | Para qué |
|---|---|
| **`scara_mover_sin_z`** | **El que está cargado.** Automático, sin Z: mueve los cubos 1 → A y 2 → B con IK, PID sobre modelo y registro. Para usar los 4 cubos, cambiar `N_CUBOS` |
| `scara_apilar_360` | Automático con Z: apila 4 cubos en 2 torres. Usar cuando la cremallera funcione |
| `prueba_motores` | Prueba cada motor por separado, despacio, con aviso por LED y Monitor serie |
| `calibrar_servos` | Calibración con perillas: A0 elige el servo y A1 da el ángulo |
| `scara_perillas_leonardo` | Modo manual con perillas: alcance, ángulo, altura, giro y pinza, con IK |

**Registro (logs).**

- Cada paso sale con su tiempo, los ángulos de la IK, el ángulo de cada servo y "ok en X s".
- Si algo falla, aparece `ERROR: ...` y al final un **RESUMEN** con el paso que falló.
- **LED:** prendido mientras trabaja, apagado si terminó bien, parpadeo si hubo error, parpadeo muy rápido al inicio si el PCA no responde.

# 7. Pendientes

1. **Eje Z:**
   - Acercar el piñón a la cremallera y comprobar que esté atornillado al eje del servo.
   - Comprobar que el servo Z gire, pasándolo al canal 0 en la prueba de motores.
2. **Pinza:** elegir el ángulo de cierre que sujeta firme el cubo (105°, 110° o 115°).
3. **Muñeca de 360°:** si se mueve sola, ajustar el neutro con `neutro 1510`.
4. Ordenar los cables, tapar la protoboard y fijar todo en la madera.
5. **Evidencias para el informe:**
   - Video de la demo.
   - Registro del Monitor serie.
   - Curva del PID con `esc j1 30`.
   - Reemplazar los datos estimados por mediciones donde se pueda.
