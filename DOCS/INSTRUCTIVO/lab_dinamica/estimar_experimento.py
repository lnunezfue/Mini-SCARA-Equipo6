"""
ESTIMACIÓN POR SIMULACIÓN de las Tablas 5 y 6 (no son mediciones).
Reproduce el ensayo de la Sesión 3 con modelos típicos de micro servo y potenciómetro:
  - servo: lazo P interno (tau ≈ 45 ms), velocidad máx. 600 °/s, zona muerta ±0,5°,
           retardo de la señal PWM (20 ms del ciclo + ~10 ms), holgura en la salida
  - Z: el potenciómetro mide el piñón: ve la holgura interna del servo (precargada por la gravedad),
       no la del piñón-cremallera ni la flexión del brazo
  - potenciómetro B10K de 270°: no linealidad ±0,8° en el tramo usado, ruido 0,8 cuentas
    (promedio de 4 lecturas), cuantización del ADC de 10 bits, juego del acople 0,3°
  - calibración con transportador / calibrador: error de referencia ±0,5° / ±0,1 mm
Genera estimado_simulacion/*.csv (mismo formato que el Arduino), la Tabla 5 y la Tabla 6.
Cuando tengan datos reales: python calibracion.py y python analisis_experimental.py con sus archivos.
"""
import os, numpy as np
AQUI = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(AQUI, "estimado_simulacion"); os.makedirs(OUT, exist_ok=True)
MM = 0.384                         # mm por grado del piñón
CNT_DEG = 1023 / 270.0             # cuentas ADC por grado del potenciómetro
Q0 = np.array([-45, 60, 60, -45.0]); QF = np.array([45, -45, 20, 45.0])

def pot_adc(angle_deg, rng, center=512, inl=0.8, noise=0.8):
    """lectura ADC (promedio de 4) de un potenciómetro centrado en 'center' a 0°"""
    a = angle_deg + inl * np.sin(np.radians(angle_deg) * 2.2)          # no linealidad suave
    raw = center + a * CNT_DEG + rng.normal(0, noise, np.shape(a))
    return np.clip(np.round(raw), 0, 1023)

def calib(q, adc, i0=0, i1=1):
    return q[i0] + (adc - adc[i0]) / (adc[i1] - adc[i0]) * (q[i1] - q[i0])

def servo_sim(ref, dt_ctrl, rng, backlash, deadband=0.5, tau=0.045, vmax=600.0, delay=0.010, preload=None):
    """ref: consigna en grados de servo cada dt_ctrl; devuelve posición de salida en el instante de muestreo"""
    sub = 20; h = dt_ctrl / sub; n = len(ref)
    motor = ref[0]; out = ref[0] - (backlash / 2 if preload == "down" else 0); res = np.zeros(n)
    hist = []
    for k in range(n):
        res[k] = out                                  # el UNO lee justo después de escribir la nueva consigna
        for s in range(sub):
            t_rel = s * h
            r = ref[k - 1] if (t_rel < delay and k > 0) else ref[k]
            e = r - motor
            if abs(e) > deadband:
                v = np.clip(e / tau, -vmax, vmax); motor += v * h
            # holgura en la salida
            if preload == "down":
                out = motor - backlash / 2
            else:
                if motor - out > backlash / 2: out = motor - backlash / 2
                elif out - motor > backlash / 2: out = motor + backlash / 2
    return res

def ensayo(T, carga_g, rep):
    rng = np.random.default_rng(1000 * rep + int(T * 10) + carga_g)
    dt = 0.020; t = np.arange(0, T + 1.0 + 1e-9, dt)
    s = np.clip(t / T, 0, 1); poly = 10 * s**3 - 15 * s**4 + 6 * s**5
    refs = Q0[None, :] + (QF - Q0)[None, :] * poly[:, None]
    tau = 0.045 * rng.uniform(0.9, 1.1); db = rng.uniform(0.4, 0.7)          # variación entre repeticiones
    # J1: salida del servo (holgura servo+horn ≈ 1,2°) y juego del acople del pot 0,3°
    j1 = servo_sim(refs[:, 0], dt, rng, backlash=1.2, deadband=db, tau=tau * (1 + 0.05 * carga_g / 20))
    # Z: el pot mide el giro del piñón = salida del servo. La holgura interna del servo (≈1°) queda
    # precargada por la gravedad y la calibración estática la absorbe; la holgura piñón-cremallera
    # y la flexión del brazo NO las ve el potenciómetro.
    zdeg = servo_sim(refs[:, 2] / MM, dt, rng, backlash=1.0, deadband=db, preload="down", tau=tau * (1 + 0.15 * carga_g / 20)) + 0.5
    return t, refs, j1, zdeg, rng

def main():
    rng = np.random.default_rng(42)
    # ---------------- Tabla 5 ----------------
    print("## Tabla 5. Calibración (estimada por simulación)\n\n| Sensor | Ángulo conocido | ADC | Ángulo estimado | Error |\n|---|---|---|---|---|")
    qa = np.array([-45, 45, 0, -20, 20.0]); ref_err_a = rng.normal(0, 0.3, 5)
    adc_a = pot_adc(qa + ref_err_a, rng); est_a = calib(qa, adc_a)
    qb = np.array([20, 60, 40, 30, 50.0]); ref_err_b = rng.normal(0, 0.06, 5)
    adc_b = pot_adc((qb + ref_err_b - 36) / MM, rng, center=505); est_b = calib(qb, adc_b)
    tab5 = []
    for sen, q, a, e, u in [("A (J1)", qa, adc_a, est_a, "°"), ("B (Z)", qb, adc_b, est_b, " mm")]:
        for i in np.argsort(q):
            print(f"| {sen} | {q[i]:g}{u} | {a[i]:.0f} | {e[i]:.2f}{u} | {q[i]-e[i]:+.2f}{u} |"); tab5.append((sen, q[i], a[i], e[i]))
    cal = dict(A=(qa[0], qa[1], adc_a[0], adc_a[1]), B=(qb[0], qb[1], adc_b[0], adc_b[1]))
    print(f"\nConstantes para el programa: A_ADCMIN={adc_a[0]:.0f} A_ADCMAX={adc_a[1]:.0f} · B_ADCMIN={adc_b[0]:.0f} B_ADCMAX={adc_b[1]:.0f}")
    # ---------------- ensayos ----------------
    conds = [("lenta_sin_carga", 4.0, 0), ("rapida_sin_carga", 2.0, 0), ("lenta_con_carga", 4.0, 20), ("rapida_con_carga", 2.0, 20)]
    print("\n## Tabla 6. Resultados (estimados por simulación, 3 repeticiones: media ± desviación)\n\n| Condición | RMSE A (°) | RMSE B (mm) | Máx. A (°) | Máx. B (mm) | RMSE B (° piñón) | Máx. B (° piñón) |\n|---|---|---|---|---|---|---|")
    res = {}
    for nombre, T, cg in conds:
        R = []
        for rep in range(1, 4):
            t, refs, j1, zdeg, r2 = ensayo(T, cg, rep)
            qa_, qb_, aa, ab = cal["A"]; qb0, qb1, ba, bb = cal["B"]
            m1 = qa_ + (pot_adc(j1 + r2.normal(0, 0.1, len(t)), r2) - aa) / (ab - aa) * (qb_ - qa_)
            m3 = qb0 + (pot_adc(zdeg - 36 / MM, r2, center=505) - ba) / (bb - ba) * (qb1 - qb0)
            np.savetxt(os.path.join(OUT, f"ESTIMADO_{nombre}_{rep}.csv"), np.column_stack([np.round(t * 1000), refs, m1, m3]), delimiter=",",
                       fmt=["%d", "%.2f", "%.2f", "%.2f", "%.2f", "%.2f", "%.2f"], header="tiempo_ms,ref1,ref2,ref3,ref4,medida1,medida3", comments="")
            eA, eB = refs[:, 0] - m1, refs[:, 2] - m3
            R.append([np.sqrt(np.mean(eA**2)), np.sqrt(np.mean(eB**2)), np.abs(eA).max(), np.abs(eB).max()])
        R = np.array(R); mu, sd = R.mean(0), R.std(0, ddof=1); res[nombre] = (mu, sd)
        print(f"| {nombre.replace('_',' ')} | {mu[0]:.2f} ± {sd[0]:.2f} | {mu[1]:.2f} ± {sd[1]:.2f} | {mu[2]:.2f} ± {sd[2]:.2f} | {mu[3]:.2f} ± {sd[3]:.2f} | {mu[1]/MM:.1f} | {mu[3]/MM:.1f} |")
    return res

if __name__ == "__main__":
    main()
