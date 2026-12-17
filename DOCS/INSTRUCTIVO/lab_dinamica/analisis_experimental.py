"""Actividad 9: error de seguimiento en las dos articulaciones instrumentadas.
  e[k] = q_ref[k] - q_med[k],  RMSE = sqrt(mean(e²)),  e_max = max|e|      (ec. 8)
J1 en grados. Z se mide en mm y también se expresa en grados del piñón (mm / 0,384).
Uso: python analisis_experimental.py lenta_sin_carga_1.csv rapida_sin_carga_1.csv ...
Genera figuras exp_<archivo>.png y la Tabla 6 en Markdown."""
import sys, os, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
MM_POR_GRADO = 0.384
print("| Condición | RMSE J1 (°) | RMSE Z (mm / ° piñón) | Máx. J1 (°) | Máx. Z (mm / ° piñón) | Retraso J1 (ms) |\n|---|---|---|---|---|---|")
for arch in sys.argv[1:]:
    d = np.genfromtxt(arch, delimiter=",", names=True)
    t = d["tiempo_ms"] / 1000
    eA = d["ref1"] - d["medida1"]; eB = d["ref3"] - d["medida3"]
    rA, rB = np.sqrt(np.mean(eA**2)), np.sqrt(np.mean(eB**2))
    mA, mB = np.abs(eA).max(), np.abs(eB).max()
    # retraso estimado por correlación cruzada (en velocidad, J1)
    vr, vm = np.gradient(d["ref1"], t), np.gradient(d["medida1"], t)
    lags = np.arange(-25, 26); dt = np.median(np.diff(t))
    cc = [np.dot(vr[max(0,-L):len(vr)-max(0,L)], vm[max(0,L):len(vm)-max(0,-L)]) for L in lags]
    lag_ms = lags[int(np.argmax(cc))] * dt * 1000
    print(f"| {os.path.basename(arch)} | {rA:.2f} | {rB:.2f} / {rB/MM_POR_GRADO:.1f} | {mA:.2f} | {mB:.2f} / {mB/MM_POR_GRADO:.1f} | {lag_ms:.0f} |")
    fig, ax = plt.subplots(2, 2, figsize=(12, 6.5), sharex=True)
    ax[0, 0].plot(t, d["ref1"], label="referencia", color="#d9622b"); ax[0, 0].plot(t, d["medida1"], label="medida", color="#2f5fd0")
    ax[0, 0].set_ylabel("J1 [°]"); ax[0, 0].legend(); ax[0, 0].set_title("J1 base")
    ax[1, 0].plot(t, eA, color="#333"); ax[1, 0].set_ylabel("error J1 [°]"); ax[1, 0].set_xlabel("t [s]")
    ax[0, 1].plot(t, d["ref3"], label="referencia", color="#d9622b"); ax[0, 1].plot(t, d["medida3"], label="medida", color="#2f5fd0")
    ax[0, 1].set_ylabel("Z [mm]"); ax[0, 1].legend(); ax[0, 1].set_title("J3 (Z)")
    ax[1, 1].plot(t, eB, color="#333"); ax[1, 1].set_ylabel("error Z [mm]"); ax[1, 1].set_xlabel("t [s]")
    for a in ax.flat: a.grid(alpha=.3)
    fig.suptitle(f"{os.path.basename(arch)} · RMSE J1 = {rA:.2f}° · RMSE Z = {rB:.2f} mm")
    fig.tight_layout(); fig.savefig(f"exp_{os.path.splitext(os.path.basename(arch))[0]}.png", dpi=110); plt.close(fig)
print("\nCon varias repeticiones de la misma condición, reporta media ± desviación estándar del RMSE.")
