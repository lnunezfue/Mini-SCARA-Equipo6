
## Verificación
- max|M - Mᵀ| = 2.17e-19
- autovalor mínimo de M = 9.856e-06 (>0: definida positiva)
- max|N + Nᵀ| con N = Ṁ − 2C = 4.34e-19 (≈0: antisimétrica)
- τ(q, 0, 0) = G(q): OK en 200 configuraciones

## M(q) en la pose de referencia (q = 0, z = 36 mm)
 [[ 2.019904e-03  7.237747e-04  0.000000e+00 -2.643256e-05]
 [ 7.237747e-04  3.263444e-04  0.000000e+00 -5.804707e-06]
 [ 0.000000e+00  0.000000e+00  5.684337e-02  0.000000e+00]
 [-2.643256e-05 -5.804707e-06  0.000000e+00  1.187631e-05]]

## Tabla 2. Torque gravitacional G(q) (J1, J2, J4 en N·m; J3 en N y torque en el servo Z en N·m)
| Art. | A (brazo extendido) | B (codo a 90°) | C (plegado, bajo, muñeca 90°) |
|---|---|---|---|
| J1 base | 0.0e+00 | 0.0e+00 | 0.0e+00 |
| J2 codo | 0.0e+00 | 0.0e+00 | 0.0e+00 |
| J3 (Z) | 0.512 N → 0.0113 N·m servo | 0.512 N → 0.0113 N·m servo | 0.512 N → 0.0113 N·m servo |
| J4 muñeca | 0.0e+00 | 0.0e+00 | 0.0e+00 |

Sensibilidad: base inclinada 2° (gravedad con componente en x):
- A (brazo extendido): G = 1.87e-04, 1.87e-04, 5.12e-01, 5.45e-05
- B (codo a 90°): G = 1.94e-03, 1.94e-03, 5.12e-01, -1.01e-04
- C (plegado, bajo, muñeca 90°): G = 1.73e-03, -1.38e-03, 5.12e-01, -3.28e-05

Momento flector sobre el eje del servo J1 (carga radial, no torque de giro): A (brazo extendido): 182.1 N·mm, B (codo a 90°): 133.2 N·mm, C (plegado, bajo, muñeca 90°): 139.4 N·mm

## Tabla 3. Parámetros de trayectoria (J3 en mm)
| Art. | q0 | qf | Duración (s) |
|---|---|---|---|
| J1 base | -45 | 45 | 4 (lenta) / 2 (rápida) |
| J2 codo | 60 | -45 | 4 (lenta) / 2 (rápida) |
| J3 (Z) | 60 | 20 | 4 (lenta) / 2 (rápida) |
| J4 muñeca | -45 | 45 | 4 (lenta) / 2 (rápida) |

## Tabla 4. Resultados de simulación (máximos absolutos)

**lenta sin carga** (T = 4 s, carga 0 g)

| Art. | q̇ máx | q̈ máx | τ máx | uso del torque de bloqueo |
|---|---|---|---|---|
| J1 base | 42.2 °/s | 32.5 °/s² | 0.000645 N·m | 0.33 % |
| J2 codo | 49.2 °/s | 37.9 °/s² | 0.000196 N·m | 0.11 % |
| J3 (Z) | 18.7 mm/s | 14.4 mm/s² | 0.513 N (0.0113 N·m en el servo) | 5.8 % |
| J4 muñeca | 42.2 °/s | 32.5 °/s² | 6.92e-06 N·m | 0.0039 % |

**rapida sin carga** (T = 2 s, carga 0 g)

| Art. | q̇ máx | q̈ máx | τ máx | uso del torque de bloqueo |
|---|---|---|---|---|
| J1 base | 84.4 °/s | 129.9 °/s² | 0.00258 N·m | 1.3 % |
| J2 codo | 98.4 °/s | 151.6 °/s² | 0.000784 N·m | 0.45 % |
| J3 (Z) | 37.5 mm/s | 57.7 mm/s² | 0.516 N (0.0113 N·m en el servo) | 5.8 % |
| J4 muñeca | 84.4 °/s | 129.9 °/s² | 2.77e-05 N·m | 0.016 % |

**lenta con carga** (T = 4 s, carga 20 g)

| Art. | q̇ máx | q̈ máx | τ máx | uso del torque de bloqueo |
|---|---|---|---|---|
| J1 base | 42.2 °/s | 32.5 °/s² | 0.00073 N·m | 0.37 % |
| J2 codo | 49.2 °/s | 37.9 °/s² | 0.000236 N·m | 0.13 % |
| J3 (Z) | 18.7 mm/s | 14.4 mm/s² | 0.71 N (0.0156 N·m en el servo) | 8 % |
| J4 muñeca | 42.2 °/s | 32.5 °/s² | 7.36e-06 N·m | 0.0042 % |

**rapida con carga** (T = 2 s, carga 20 g)

| Art. | q̇ máx | q̈ máx | τ máx | uso del torque de bloqueo |
|---|---|---|---|---|
| J1 base | 84.4 °/s | 129.9 °/s² | 0.00292 N·m | 1.5 % |
| J2 codo | 98.4 °/s | 151.6 °/s² | 0.000943 N·m | 0.54 % |
| J3 (Z) | 37.5 mm/s | 57.7 mm/s² | 0.713 N (0.0157 N·m en el servo) | 8 % |
| J4 muñeca | 84.4 °/s | 129.9 °/s² | 2.95e-05 N·m | 0.017 % |

Figuras en ./lab_dinamica/figuras
