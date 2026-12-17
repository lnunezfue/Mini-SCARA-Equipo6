"""
Modelo dinámico del Mini SCARA v2 (4 GDL: J1 R, J2 R, J3 P (Z), J4 R)
  M(q) q'' + C(q,q') q' + G(q) = tau
Implementa las ecuaciones (1)–(7) de la guía con Jacobianos de los centros de masa
y símbolos de Christoffel. Unidades SI internas (rad, m, kg); las tablas se imprimen
en grados, mm, N y N·m.

Uso:  python modelo_dinamico.py            (lee parametros_estimados.json)
      python modelo_dinamico.py mis.json   (con parámetros medidos)
Salidas: carpeta figuras/, resultados.json y tablas en consola (Markdown).
"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

AQUI = os.path.dirname(os.path.abspath(__file__))
PAR = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(AQUI, "parametros_estimados.json")))
G0 = 9.81
L1, L2 = 0.070, 0.060                       # longitudes de los brazos (m)
TIPO = ["R", "R", "P", "R"]                  # tipo de articulación
NOMBRES = ["J1 base", "J2 codo", "J3 (Z)", "J4 muñeca"]

# ---------------- Denavit–Hartenberg estándar ----------------
#  i | theta_i | d_i | a_i | alpha_i
#  1 |   q1    |  0  | L1  |   0
#  2 |   q2    |  0  | L2  |   0
#  3 |   0     | q3  |  0  |   0      (q3 = altura de la punta de los dedos sobre la mesa)
#  4 |   q4    |  0  |  0  |   0
def dh(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])

def marcos(q):
    q1, q2, q3, q4 = q
    filas = [(q1, 0, L1, 0), (q2, 0, L2, 0), (0, q3, 0, 0), (q4, 0, 0, 0)]
    T = [np.eye(4)]
    for f in filas:
        T.append(T[-1] @ dh(*f))
    return T                                  # T[0]=base, T[i]=marco i

# ---------------- eslabones (masa, CoM local, inercia en el CoM) ----------------
def eslabones(carga_kg=0.0):
    L = []
    for i in range(1, 5):
        d = PAR["links"][str(i)]
        L.append(dict(m=d["m"], c=np.array(d["com_local"]), I=np.array(d["I_com"])))
    if carga_kg > 0:                          # carga puntual entre los dedos (eslabón 4)
        l4 = L[3]; pc = np.array([-0.001, 0, 0.001]); m = l4["m"] + carga_kg
        c = (l4["m"] * l4["c"] + carga_kg * pc) / m
        d1, d2 = l4["c"] - c, pc - c
        I = l4["I"] + l4["m"] * (d1 @ d1 * np.eye(3) - np.outer(d1, d1)) + carga_kg * (d2 @ d2 * np.eye(3) - np.outer(d2, d2))
        L[3] = dict(m=m, c=c, I=I)
    return L

def jacobianos(q, T, i, c_local):
    """Jv, Jw (3x4) del punto c_local del eslabón i (1..4)."""
    p = (T[i] @ np.append(c_local, 1))[:3]
    Jv, Jw = np.zeros((3, 4)), np.zeros((3, 4))
    for j in range(1, i + 1):
        z, o = T[j - 1][:3, 2], T[j - 1][:3, 3]
        if TIPO[j - 1] == "R":
            Jv[:, j - 1] = np.cross(z, p - o); Jw[:, j - 1] = z
        else:
            Jv[:, j - 1] = z
    return Jv, Jw, p

I_PIN, R_PIN = PAR["I_pinon_eje"], PAR["r_pinon"]

def matriz_M(q, L):
    T = marcos(q); M = np.zeros((4, 4))
    for i, l in enumerate(L, start=1):
        Jv, Jw, _ = jacobianos(q, T, i, l["c"])
        R = T[i][:3, :3]
        M += l["m"] * Jv.T @ Jv + Jw.T @ R @ l["I"] @ R.T @ Jw
    M[2, 2] += I_PIN / R_PIN ** 2             # inercia del piñón reflejada al eje prismático
    return M

def vector_G(q, L, g=np.array([0, 0, -G0])):
    T = marcos(q); G = np.zeros(4)
    for i, l in enumerate(L, start=1):
        Jv, _, _ = jacobianos(q, T, i, l["c"])
        G -= Jv.T @ (l["m"] * g)
    return G

def dM_dq(q, L, h=1e-6):
    D = np.zeros((4, 4, 4))                   # D[:,:,k] = dM/dq_k
    for k in range(4):
        e = np.zeros(4); e[k] = h
        D[:, :, k] = (matriz_M(q + e, L) - matriz_M(q - e, L)) / (2 * h)
    return D

def christoffel(q, L):
    D = dM_dq(q, L); c = np.zeros((4, 4, 4))
    for i in range(4):
        for j in range(4):
            for k in range(4):
                c[i, j, k] = 0.5 * (D[i, j, k] + D[i, k, j] - D[j, k, i])   # ec. (4)
    return c

def matriz_C(q, qd, L):
    c = christoffel(q, L)
    return np.einsum("ijk,k->ij", c, qd)      # C_ij = sum_k c_ijk qd_k  ->  [C qd]_i = sum_jk c_ijk qd_j qd_k

def tau_inversa(q, qd, qdd, L, g=np.array([0, 0, -G0])):
    return matriz_M(q, L) @ qdd + matriz_C(q, qd, L) @ qd + vector_G(q, L, g)

# ---------------- conversión de unidades ----------------
def a_SI(qdeg):                                # [deg, deg, mm, deg] -> [rad, rad, m, rad]
    q = np.array(qdeg, dtype=float)
    return np.array([np.radians(q[0]), np.radians(q[1]), q[2] / 1000, np.radians(q[3])])
def de_SI(x):                                  # inverso (vale para q, qd, qdd)
    x = np.atleast_2d(x)
    return np.column_stack([np.degrees(x[:, 0]), np.degrees(x[:, 1]), x[:, 2] * 1000, np.degrees(x[:, 3])])

# ---------------- trayectoria quíntica (ec. 5–7) ----------------
def quintica(q0, qf, T, t):
    s = np.clip(t / T, 0, 1)[:, None]; dq = (qf - q0)[None, :]
    q = q0 + dq * (10 * s**3 - 15 * s**4 + 6 * s**5)
    qd = dq / T * (30 * s**2 - 60 * s**3 + 30 * s**4)
    qdd = dq / T**2 * (60 * s - 180 * s**2 + 120 * s**3)
    return q, qd, qdd

# ---------------- actuadores ----------------
ACT = [("MG90S directo", 0.196), ("SG90 directo", 0.176), ("MG90S + piñón-cremallera r=22 mm", 0.196), ("SG90 directo", 0.176)]
VEL_SERVO = 600.0                              # °/s (0,10 s/60° a 4,8 V)

def main():
    os.makedirs(os.path.join(AQUI, "figuras"), exist_ok=True)
    res = {}
    L0 = eslabones()
    # ---------- verificaciones del modelo (Actividad 4) ----------
    rng = np.random.default_rng(1); sim_err = 0; mineig = 1e9; skew = 0
    for _ in range(200):
        q = a_SI([rng.uniform(-90, 90), rng.uniform(-90, 90), rng.uniform(6, 66), rng.uniform(-90, 90)])
        qd = rng.normal(0, 1, 4)
        M = matriz_M(q, L0); sim_err = max(sim_err, np.abs(M - M.T).max()); mineig = min(mineig, np.linalg.eigvalsh(M).min())
        Md = np.einsum("ijk,k->ij", dM_dq(q, L0), qd); N = Md - 2 * matriz_C(q, qd, L0); skew = max(skew, np.abs(N + N.T).max())
        assert np.allclose(tau_inversa(q, np.zeros(4), np.zeros(4), L0), vector_G(q, L0))
    res["verificacion"] = dict(asimetria_max=sim_err, autovalor_min=mineig, antisimetria_Mdot_2C=skew)
    print(f"\n## Verificación\n- max|M - Mᵀ| = {sim_err:.2e}\n- autovalor mínimo de M = {mineig:.3e} (>0: definida positiva)\n- max|N + Nᵀ| con N = Ṁ − 2C = {skew:.2e} (≈0: antisimétrica)\n- τ(q, 0, 0) = G(q): OK en 200 configuraciones")
    print("\n## M(q) en la pose de referencia (q = 0, z = 36 mm)\n", np.array2string(matriz_M(a_SI([0, 0, 36, 0]), L0), precision=6))

    # ---------- Tabla 2: torques gravitacionales ----------
    conf = {"A (brazo extendido)": [0, 0, 36, 0], "B (codo a 90°)": [0, 90, 36, 0], "C (plegado, bajo, muñeca 90°)": [45, -90, 10, 90]}
    ang = np.radians(2.0); g_incl = np.array([G0 * np.sin(ang), 0, -G0 * np.cos(ang)])   # base inclinada 2° (sensibilidad)
    print("\n## Tabla 2. Torque gravitacional G(q) (J1, J2, J4 en N·m; J3 en N y torque en el servo Z en N·m)")
    print("| Art. | " + " | ".join(conf) + " |\n|---|" + "---|" * len(conf))
    tab2 = {}
    for k, v in conf.items():
        G = vector_G(a_SI(v), L0); Gi = vector_G(a_SI(v), L0, g_incl); tab2[k] = dict(G=G.tolist(), G_incl2=Gi.tolist())
    for j in range(4):
        cel = []
        for k in conf:
            G = tab2[k]["G"][j]
            cel.append(f"{G:.3f} N → {G*R_PIN:.4f} N·m servo" if j == 2 else f"{G:.1e}")
        print(f"| {NOMBRES[j]} | " + " | ".join(cel) + " |")
    print("\nSensibilidad: base inclinada 2° (gravedad con componente en x):")
    for k in conf: print(f"- {k}: G = " + ", ".join(f"{x:.2e}" for x in tab2[k]["G_incl2"]))
    # momento flector sobre el eje de J1 (no es torque articular)
    mb = {}
    for k, v in conf.items():
        T = marcos(a_SI(v)); Mb = np.zeros(3)
        for i, l in enumerate(L0, start=1):
            p = (T[i] @ np.append(l["c"], 1))[:3]; Mb += np.cross(p * np.array([1, 1, 0]), l["m"] * np.array([0, 0, -G0]))
        mb[k] = float(np.linalg.norm(Mb[:2]))
    print("\nMomento flector sobre el eje del servo J1 (carga radial, no torque de giro): " + ", ".join(f"{k}: {v*1000:.1f} N·mm" for k, v in mb.items()))
    res["tabla2"] = tab2; res["momento_flector_J1_Nm"] = mb

    # ---------- Tabla 3 + simulación (Actividades 5 y 6) ----------
    q0d, qfd = [-45, 60, 60, -45], [45, -45, 20, 45]
    q0, qf = a_SI(q0d), a_SI(qfd)
    print("\n## Tabla 3. Parámetros de trayectoria (J3 en mm)")
    print("| Art. | q0 | qf | Duración (s) |\n|---|---|---|---|")
    for j in range(4): print(f"| {NOMBRES[j]} | {q0d[j]} | {qfd[j]} | 4 (lenta) / 2 (rápida) |")
    casos = [("lenta_sin_carga", 4.0, 0.0), ("rapida_sin_carga", 2.0, 0.0), ("lenta_con_carga", 4.0, 0.020), ("rapida_con_carga", 2.0, 0.020)]
    res["simulacion"] = {}
    for nombre, T, mc in casos:
        L = eslabones(mc); t = np.arange(0, T + 1e-9, 0.005)
        q, qd, qdd = quintica(q0, qf, T, t)
        tau = np.array([tau_inversa(q[k], qd[k], qdd[k], L) for k in range(len(t))])
        Q, QD, QDD = de_SI(q), de_SI(qd), de_SI(qdd)
        mx = dict(qd=np.abs(QD).max(0).tolist(), qdd=np.abs(QDD).max(0).tolist(), tau=np.abs(tau).max(0).tolist())
        res["simulacion"][nombre] = mx
        np.savetxt(os.path.join(AQUI, "figuras", f"sim_{nombre}.csv"), np.column_stack([t, Q, QD, QDD, tau]), delimiter=",", fmt="%.6g",
                   header="t_s,q1_deg,q2_deg,q3_mm,q4_deg,qd1,qd2,qd3,qd4,qdd1,qdd2,qdd3,qdd4,tau1_Nm,tau2_Nm,F3_N,tau4_Nm", comments="")
        fig, ax = plt.subplots(4, 4, figsize=(15, 10), sharex=True)
        filas = [(Q, ["°", "°", "mm", "°"], "Posición"), (QD, ["°/s", "°/s", "mm/s", "°/s"], "Velocidad"),
                 (QDD, ["°/s²", "°/s²", "mm/s²", "°/s²"], "Aceleración"), (tau, ["N·m", "N·m", "N", "N·m"], "Torque / fuerza")]
        for r, (Y, u, nom) in enumerate(filas):
            for j in range(4):
                a = ax[r, j]; a.plot(t, Y[:, j], color="#d9622b" if r < 3 else "#2f5fd0", lw=1.8)
                a.grid(alpha=.3); a.set_ylabel(f"{nom} [{u[j]}]", fontsize=8)
                if r == 0: a.set_title(NOMBRES[j])
                if r == 3: a.set_xlabel("t [s]")
        fig.suptitle(f"Mini SCARA v2 · {nombre.replace('_', ' ')} · T = {T:.0f} s · carga = {mc*1000:.0f} g", fontsize=12)
        fig.tight_layout(); fig.savefig(os.path.join(AQUI, "figuras", f"sim_{nombre}.png"), dpi=110); plt.close(fig)
    print("\n## Tabla 4. Resultados de simulación (máximos absolutos)")
    for nombre, T, mc in casos:
        mx = res["simulacion"][nombre]
        print(f"\n**{nombre.replace('_', ' ')}** (T = {T:.0f} s, carga {mc*1000:.0f} g)\n\n| Art. | q̇ máx | q̈ máx | τ máx | uso del torque de bloqueo |\n|---|---|---|---|---|")
        for j in range(4):
            u = ("mm/s", "mm/s²", "N") if j == 2 else ("°/s", "°/s²", "N·m")
            tau_servo = mx["tau"][j] * R_PIN if j == 2 else mx["tau"][j]
            print(f"| {NOMBRES[j]} | {mx['qd'][j]:.1f} {u[0]} | {mx['qdd'][j]:.1f} {u[1]} | {mx['tau'][j]:.3g} {u[2]}" +
                  (f" ({tau_servo:.4f} N·m en el servo)" if j == 2 else "") + f" | {100*tau_servo/ACT[j][1]:.2g} % |")
    json.dump(res, open(os.path.join(AQUI, "resultados.json"), "w"), indent=2)
    print("\nFiguras en", os.path.join(AQUI, "figuras"))

if __name__ == "__main__":
    main()
