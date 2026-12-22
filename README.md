# Mini SCARA paletizador

Brazo tipo SCARA a escala (estilo Epson), impreso en 3D, que apila cubos de 20 mm en dos torres usando cinemática inversa.
Proyecto final del curso de Robótica / Dinámica – **Equipo 6**.

**Universidad Nacional Jorge Basadre Grohmann (UNJBG), Tacna**
Escuela Profesional de Ingeniería en Informática y Sistemas · Docente: Ing. Reynaldo Alfonte Zapana

Participantes del presente proyecto:
- Sebastian Tomás Linares Liendo 2022-119010
- Luis Sebastián Núñez Fuentes 2022-119035
- Hayner Joshua Rivero Flores 2022-119092
- Reynaldo Vilca Zurita 2022-119099

## Video de funcionamiento (5 min)

> **PEGAR AQUÍ EL ENLACE:** `https://...`  (ver `VIDEO/LEEME.md`)

## Qué hace el robot (alcance real)

- 4 grados de libertad + pinza: J1 y J2 (brazos, servos de 180°), Z (cremallera-piñón, servo 360° controlado por tiempo), muñeca J4 (servo 360°), pinza.
- Calcula con **cinemática inversa** (L1 = 70 mm, L2 = 60 mm, límite ±90° por articulación) los ángulos J1/J2 para llegar a un punto (x, y).
- Secuencia automática **funcional: 3 cubos** (37 pasos): cubos 1 y 2 → torre A, cubo 3 → torre B. El cubo 4 está fuera de alcance útil y el código lo omite a propósito.
- Movimiento suave con rampa de coseno entre posiciones.
- Control por monitor serie (115200 baudios): `go`, `stop`, `next`, `rep`, `centrar`, `pos`, `abrir`, `cerrar`, `subir`, `bajar`, etc.

### Lo que NO hace (para no atribuirle funciones que no tiene)

- El **firmware funcional no implementa PID**: los servos de hobby se mueven en lazo abierto (posición por PWM) y el eje Z se mueve **por tiempo**, sin sensor de posición.
- El **PID es un modelo simulado** (modelo dinámico J·θ̈ + b·θ̇ = τ, ver `lab_dinamica/` y el panel web). Sus resultados (≈5,2 % de sobreimpulso, ≈0,82 s de asentamiento) son **de simulación, no mediciones del robot**.
- No hay telemetría real de sensores; el panel web en modo “en vivo” solo reconstruye la trayectoria a partir de las líneas de log del firmware.
- El póster (`DOCS/POSTER/`) menciona 4 cubos y PID; el código funcional actual hace 3 cubos y no tiene PID. Se debe aclarar en la exposición.

## Estructura del repositorio

```
REPOSITORIO
├── ROBOT
│   └── STL            piezas 3D (base, J4, refuerzos, opcionales, ensamble)
├── WEB                panel web de simulación y monitoreo
├── FIRMWARE           código Arduino (funcional, auxiliares, histórico)
├── DOCS
│   ├── INSTRUCTIVO    instructivo, montaje, cableado, informes, plantillas, fotos, CAD, lab. de dinámica
│   └── POSTER         póster (PNG/PDF) y guías de exposición
├── VIDEO              enlace del video de 5 min
└── README.md
```

El código funcional está en `FIRMWARE/mini_scara_funcional/`. El instructivo paso a paso está en `DOCS/INSTRUCTIVO/INSTRUCTIVO.md`.

## Inicio rápido

1. Imprimir piezas de `ROBOT/STL/` (ver `DOCS/INSTRUCTIVO/INSTRUCTIVO.md`).
2. Armar y cablear según `DOCS/INSTRUCTIVO/montaje/Manual_Mini_SCARA_montaje_y_cableado.pdf`.
3. Instalar en Arduino IDE la librería **Adafruit PWM Servo Driver**, abrir `FIRMWARE/mini_scara_funcional/mini_scara_funcional.ino`, placa **Arduino Leonardo**, cargar.
4. Monitor serie a 115200 baudios y escribir `go`.
5. (Opcional) abrir `WEB/Panel_Mini_SCARA_simulacion.html` para ver la simulación.

## Licencia

Proyecto académico. Si se publica en GitHub, elegir una licencia (por ejemplo MIT para el código y CC BY 4.0 para modelos y documentos).
