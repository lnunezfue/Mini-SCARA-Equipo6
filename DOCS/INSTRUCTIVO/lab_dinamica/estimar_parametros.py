"""Estima masas, centros de masa e inercias de los eslabones del Mini SCARA v2
a partir del modelo CAD (scara.py) y de los datos de catálogo de los servos.
Salida: parametros_estimados.json (SI: kg, m, kg·m²), expresados en los marcos D-H."""
import json, math, sys, os
import numpy as np, trimesh
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import manifold3d as mf
mf.set_circular_segments(48)
from scara import *
exec(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'export_all.py')).read().split('for k in ("horn_w"')[0])

RHO_PLA = 1.24e-3     # g/mm³
T_SHELL = 1.1         # mm: espesor medio de paredes (3 perímetros) y capas superior/inferior
INFILL  = 0.20
def pla_mass(m):
    tm = to_trimesh(m); V = tm.volume; A = tm.area
    Vs = min(V, A * T_SHELL)
    return RHO_PLA * (Vs + INFILL * (V - Vs))      # g

# masa (g) de componentes comprados — catálogo / medición típica
M_SG90, M_MG90S = 9.0, 13.4
M_HORN2, M_HORN1, M_HSCREW, M_TABSCR2, M_POT = 0.7, 0.4, 0.3, 0.8, 6.0

def body(mesh, grams):
    tm = to_trimesh(mesh)
    if not tm.is_volume: tm.fix_normals()
    tm.density = (grams / 1000.0) / tm.volume                     # kg/mm³ (mesh en mm)
    mp = tm.mass_properties
    com = np.array(mp['center_mass']) * 1e-3
    I = np.array(mp['inertia']) * 1e-6                             # kg·mm² -> kg·m² (inercia en el CoM)
    return dict(m=grams/1000.0, com=com, I=I)

pot_body = lambda c: cylz(0,0,8.25,-5,5).translate(c)
X = L1 + L2
pinion_c = [L1 + PIN_CX, 0, PIN_CZ]
LINKS = {
 1: [("brazo 1 (PLA)", P['arm1'], pla_mass(P['arm1'])), ("servo J2 SG90", P['sv2'], M_SG90),
     ("tornillos J2", P['scr_j2'], M_TABSCR2), ("horn J1", P['horn_j1'], M_HORN2), ("tornillo horn J1", P['hs_j1'], M_HSCREW),
     ("acople pot J1", make_pot_j1_coupler(), pla_mass(make_pot_j1_coupler()))],
 2: [("brazo 2 (PLA)", P['arm2'], pla_mass(P['arm2'])), ("tapa (PLA)", P['lid'], pla_mass(P['lid'])),
     ("servo Z MG90S", P['sv3'], M_MG90S), ("tornillos Z", P['scr_z'], M_TABSCR2),
     ("horn J2", P['horn_j2'], M_HORN2), ("tornillo horn J2", P['hs_j2'], M_HSCREW),
     ("piñón (PLA)", P['pin'], pla_mass(P['pin'])), ("horn piñón", P['horn_z'], M_HORN2), ("tornillo piñón", P['hs_z'], M_HSCREW),
     ("soporte pot Z (PLA)", make_pot_z_bracket(), pla_mass(make_pot_z_bracket())),
     ("potenciómetro Z", cyly(pinion_c[0], pinion_c[2], 8.25, -38, -28), M_POT),
     ("acople pot Z", make_pot_z_coupler(), pla_mass(make_pot_z_coupler()))],
 3: [("cremallera (PLA)", P['rack'], pla_mass(P['rack'])), ("muñeca (PLA)", P['wrist'], pla_mass(P['wrist'])),
     ("servo J4 SG90", P['svw'], M_SG90), ("tornillos J4", P['scr_w'], M_TABSCR2)],
 4: [("cuerpo pinza (PLA)", P['grip'], pla_mass(P['grip'])), ("dedo móvil (PLA)", P['fing'], pla_mass(P['fing'])),
     ("servo pinza SG90", P['sv4'], M_SG90), ("tornillos pinza", P['scr_g'], M_TABSCR2),
     ("horn pinza", P['horn_g'], M_HORN1), ("tornillo horn pinza", P['hs_g'], M_HSCREW),
     ("horn J4", P['horn_w'], M_HORN2), ("tornillo horn J4", P['hs_w'], M_HSCREW)],
}
# origen de cada marco D-H en la pose del CAD (q1=q2=q4=0, q3 = altura de la punta de los dedos)
q3_cad = (ZB - (G_DROP + 48.0)) * 1e-3
ORIG = {1: np.array([L1, 0, 0])*1e-3, 2: np.array([X, 0, 0])*1e-3, 3: np.array([X*1e-3, 0, q3_cad]), 4: np.array([X*1e-3, 0, q3_cad])}
out = {"descripcion": "Parámetros estimados desde CAD (PLA 20% gyroid, 3 perímetros) + catálogo de servos. Marcos D-H estándar.",
       "q3_cad_m": q3_cad, "links": {}, "detalle": {}}
for i, items in LINKS.items():
    bodies = [body(mesh, g) for (_, mesh, g) in items]
    m = sum(b['m'] for b in bodies)
    com = sum(b['m'] * b['com'] for b in bodies) / m
    I = np.zeros((3, 3))
    for b in bodies:
        d = b['com'] - com
        I += b['I'] + b['m'] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    out["links"][str(i)] = {"m": m, "com_local": (com - ORIG[i]).tolist(), "I_com": I.tolist()}
    out["detalle"][str(i)] = [(n, round(g, 2)) for (n, _, g) in items]
    print(f"Eslabón {i}: m = {m*1000:6.1f} g   CoM (marco {i}) = {np.round((com-ORIG[i])*1000,1)} mm   Izz = {I[2,2]:.3e} kg·m²")
# inercia del piñón alrededor de su eje (reflejada al eje prismático como I/r²)
pin_b = body(P['pin'], pla_mass(P['pin']) + M_HORN2 + M_HSCREW)
ax = np.array([0, 1, 0]); out["I_pinon_eje"] = float(ax @ pin_b['I'] @ ax); out["r_pinon"] = PIN_R * 1e-3
# carga útil: cubo de 20 mm en la pinza (centro 1 mm sobre la punta de los dedos, eje U)
cube = cylz(0,0,1,0,1)
out["cubo_impreso_g"] = round(pla_mass(M.cube([20,20,20])), 2)
out["base_fija_g"] = round(pla_mass(P['base']) + pla_mass(P['torre']) + M_MG90S, 1)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "parametros_estimados.json"), "w"), indent=2, ensure_ascii=False)
print("cubo impreso (g):", out["cubo_impreso_g"], " I_piñón:", out["I_pinon_eje"])
for i in out["detalle"]: print(i, out["detalle"][i])
