# Lab de dinámica · Mini SCARA v2 (4 GDL)

Primera versión: masas, centros de masa e inercias ESTIMADOS desde el CAD.
Cuando pesen las piezas, editen `parametros_estimados.json` (campo "m" de cada eslabón, en kg)
y vuelvan a ejecutar `python modelo_dinamico.py`.

Requisitos: Python 3 con numpy y matplotlib (`pip install numpy matplotlib pyserial`).

| Archivo | Qué hace |
|---|---|
| estimar_parametros.py | Recalcula los parámetros desde el CAD (necesita la carpeta del proyecto y manifold3d/trimesh) |
| parametros_estimados.json | Masas, CoM e inercias por eslabón (SI, marcos D-H) |
| modelo_dinamico.py | M(q), C(q,q̇), G(q), verificaciones, Tablas 2-4 y gráficas en figuras/ |
| salida_modelo.md | Resultado de la última ejecución |
| arduino/lab_dinamica_uno/lab_dinamica_uno.ino | Trayectoria quíntica de los 4 GDL + lectura de A0/A1 + CSV (Arduino UNO) |
| capturar_csv.py | Guarda un ensayo del UNO en CSV: `python capturar_csv.py COM5 l lenta_sin_carga_1.csv` |
| calibracion.py | Tabla 5 desde sus lecturas ADC (formato de calibracion_EJEMPLO.csv; los números del ejemplo son ficticios) |
| analisis_experimental.py | Tabla 6: RMSE, error máximo, retraso y gráficas: `python analisis_experimental.py *.csv` |
| ejemplo_ficticio/ | CSV FICTICIOS solo para probar los scripts. No son mediciones |
| estimar_experimento.py | Estima por simulación las Tablas 5 y 6 (modelo de servo y potenciómetro) → salida_estimacion.md |
| estimado_simulacion/ | CSV y gráficas del ensayo ESTIMADO (mismo formato que el Arduino). Reemplazar por los datos reales |
| stl/ | Brazo 2 corregido (04) y piezas 13-16 de los potenciómetros |

Conexiones (Arduino UNO): servos J1 D3, J2 D5, Z D6, J4 D10, pinza D9 (alimentados por la fuente de 5 V externa, GND común).
Potenciómetros 10 kΩ: extremos a 5V y GND del UNO; cursor J1 → A0, cursor Z → A1.
