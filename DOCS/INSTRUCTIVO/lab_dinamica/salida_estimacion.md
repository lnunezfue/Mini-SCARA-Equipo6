## Tabla 5. Calibración (estimada por simulación)

| Sensor | Ángulo conocido | ADC | Ángulo estimado | Error |
|---|---|---|---|---|
| A (J1) | -45° | 338 | -45.00° | +0.00° |
| A (J1) | -20° | 435 | -19.77° | -0.23° |
| A (J1) | 0° | 513 | 0.52° | -0.52° |
| A (J1) | 20° | 587 | 19.77° | +0.23° |
| A (J1) | 45° | 684 | 45.00° | +0.00° |
| B (Z) | 20 mm | 344 | 20.00 mm | +0.00 mm |
| B (Z) | 30 mm | 445 | 30.07 mm | -0.07 mm |
| B (Z) | 40 mm | 545 | 40.05 mm | -0.05 mm |
| B (Z) | 50 mm | 646 | 50.12 mm | -0.12 mm |
| B (Z) | 60 mm | 745 | 60.00 mm | +0.00 mm |

Constantes para el programa: A_ADCMIN=338 A_ADCMAX=684 · B_ADCMIN=344 B_ADCMAX=745

## Tabla 6. Resultados (estimados por simulación, 3 repeticiones: media ± desviación)

| Condición | RMSE A (°) | RMSE B (mm) | Máx. A (°) | Máx. B (mm) | RMSE B (° piñón) | Máx. B (° piñón) |
|---|---|---|---|---|---|---|
| lenta sin carga | 1.90 ± 0.05 | 0.75 ± 0.02 | 3.57 ± 0.17 | 1.50 ± 0.09 | 2.0 | 3.9 |
| rapida sin carga | 3.12 ± 0.03 | 1.30 ± 0.02 | 6.20 ± 0.08 | 2.68 ± 0.10 | 3.4 | 7.0 |
| lenta con carga | 2.02 ± 0.01 | 0.86 ± 0.00 | 3.79 ± 0.09 | 1.70 ± 0.04 | 2.3 | 4.4 |
| rapida con carga | 3.21 ± 0.09 | 1.45 ± 0.05 | 6.39 ± 0.25 | 2.93 ± 0.11 | 3.8 | 7.6 |
