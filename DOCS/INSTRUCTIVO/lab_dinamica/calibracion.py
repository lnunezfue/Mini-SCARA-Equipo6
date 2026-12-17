"""Tabla 5: calibración de los potenciómetros (ajuste de dos puntos de la guía).
Edita calibracion_lecturas.csv con tus lecturas: sensor,angulo_conocido,adc
Las dos primeras filas de cada sensor son los puntos de calibración (q_min y q_max);
las demás son posiciones intermedias de verificación.
Uso: python calibracion.py [calibracion_lecturas.csv]"""
import sys, csv, collections
arch = sys.argv[1] if len(sys.argv) > 1 else "calibracion_EJEMPLO.csv"
filas = collections.OrderedDict()
for r in csv.DictReader(open(arch)):
    filas.setdefault(r["sensor"], []).append((float(r["angulo_conocido"]), float(r["adc"])))
print("| Sensor | Ángulo conocido | ADC | Ángulo estimado | Error |\n|---|---|---|---|---|")
for sen, d in filas.items():
    (qmin, amin), (qmax, amax) = d[0], d[1]
    for q, a in d:
        est = qmin + (a - amin) / (amax - amin) * (qmax - qmin)
        print(f"| {sen} | {q:g} | {a:g} | {est:.2f} | {q - est:+.2f} |")
    pend = (qmax - qmin) / (amax - amin)
    print(f"\nSensor {sen}: A_ADCMIN={amin:g}, A_ADCMAX={amax:g}, qmin={qmin:g}, qmax={qmax:g} → {pend:.4f} unidades/cuenta ADC "
          f"(resolución ≈ {abs(pend):.3f} por cuenta)\n")
