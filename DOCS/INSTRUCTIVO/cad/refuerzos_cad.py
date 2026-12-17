"""Piezas añadidas (sin modificar el robot):
 A1 puente superior J1 + tapa pivote  (brazo se inclina)
 A2 collar patín bajo el brazo 1      (brazo se inclina, alternativa)
 B1 presor rígido de cremallera       (cremallera se cae)
 B2 presor con resorte (flexión)      (cremallera se cae, alternativa)
"""
import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scara import *

OUTD = os.path.join(os.path.dirname(__file__), "stl")
os.makedirs(OUTD, exist_ok=True)

# ---------------- A1: puente superior J1 (world coords) ----------------
ZT = S_BASE + 40.0          # 196 tower top
def make_puente():
    top = ZT + 10.5         # 206.5
    p = box(-52.3, -34, -30.3, 30.3, ZT, top)                    # pad over the whole tower top (+ lip overhang)
    p -= box(-50.5, -33.5, -20.6, -15.4, ZT - 0.5, ZT + 1.6)     # clear tower decorative screws
    p -= box(-50.5, -33.5, 15.4, 20.6, ZT - 0.5, ZT + 1.6)
    for s in (-1, 1):                                            # side lips (locate on tower)
        p += box(-50, -34, s * 28.3, s * 30.3, ZT - 7, top) if s > 0 else box(-50, -34, -30.3, -28.3, ZT - 7, top)
    p += box(-52.3, -50.3, -30.3, 30.3, ZT - 7, top)             # rear lip
    # zip-tie path: groove on top + notches in side lips (tie goes through the tower cable hole x=-38)
    p -= box(-40.6, -35.4, -31, 31, top - 1.6, top + 1)
    for s in (-1, 1):
        y0, y1 = (28.0, 31) if s > 0 else (-31, -28.0)
        p -= box(-40.6, -35.4, y0, y1, ZT - 8, top + 1)
    p += box(-36, 7, -7, 7, ZT + 0.5, top)                       # beam to the J1 axis
    p += cylz(0, 0, 8, 184.0, top)                               # post
    p += cylz(0, 0, 2.9, 172.5, 184.5)                           # pin Ø5.8 (rides in the cap sleeve)
    p += M.hull(box(-36, -26, -7, 7, top - 0.1, top) + box(-36, -34, -7, 7, ZT + 0.5, ZT + 1))  # small gusset
    return p

def make_tapa_pivote():
    c = cylz(0, 0, 15, S_J2, S_J2 + 3.5)
    c -= cylz(0, 0, 5, S_J2 - 1, S_J2 + 3.0)                      # recess over the J1 screw head + washer
    c += cylz(0, 0, 7, S_J2 + 3.5, 183.0)                        # sleeve
    c -= cylz(0, 0, 3.1, S_J2 + 3.0, 184)                        # bore Ø6.2
    return c

# ---------------- A2: collar patín (world coords) ----------------
COLLAR_TOP = S_BASE - 1.5      # 154.5 ; felt pads (2-3 mm) glued under arm 1 close the gap
def make_collar():
    fp = base_footprint()
    ring = fp.offset(14, mf.JoinType.Round) - fp.offset(0.3, mf.JoinType.Round)
    front = rect(-22, 60, -60, 60)
    plate = prism(ring ^ front, COLLAR_TOP - 3.5, COLLAR_TOP)
    skirt_cs = (fp.offset(2.8, mf.JoinType.Round) - fp.offset(0.3, mf.JoinType.Round)) ^ front
    skirt = prism(skirt_cs, COLLAR_TOP - 28, COLLAR_TOP)
    col = plate + skirt
    # gussets under the plate
    for a in (-60, -30, 0, 30, 60):
        g = box(28.2, 42, -1.2, 1.2, COLLAR_TOP - 14, COLLAR_TOP - 3.4)
        g = g - M.hull(box(31, 43, -2, 2, COLLAR_TOP - 15, COLLAR_TOP - 14) + box(42.5, 43, -2, 2, COLLAR_TOP - 15, COLLAR_TOP - 3.6))
        col += g.rotate([0, 0, a])
    # zip-tie channel around the skirt (tie goes all around the base)
    tie = (fp.offset(4.0, mf.JoinType.Round) - fp.offset(2.2, mf.JoinType.Round)) ^ front
    col -= prism(tie, COLLAR_TOP - 24, COLLAR_TOP - 19.5)
    return col

# ---------------- B: presores de cremallera (arm-2 local, then +L1) ----------------
RACK_BACK = L2 + 4.5           # 64.5
def inner_space(extra=0.15):
    return prism(arm2_footprint().offset(-2.5 - extra, mf.JoinType.Round), 150, 260)

ZP0, ZP1 = 180.0, 212.0        # around the pinion centre (PIN_CZ = 198)
def make_presor_rigido():
    b = box(RACK_BACK + 0.25, 75, -4.6, 4.6, ZP0, ZP1)
    for s in (-1, 1):                                            # side wings that keep the rack centred
        y0, y1 = (3.8, 4.6) if s > 0 else (-4.6, -3.8)
        b += box(61.0, RACK_BACK + 0.3, y0, y1, ZP0, ZP1)
    b = b ^ inner_space()
    return b.translate([L1, 0, 0])

def make_presor_resorte():
    back = box(67.2, 75, -4.6, 4.6, ZP0, ZP1) ^ inner_space()    # backbone glued to the wall
    ends = box(RACK_BACK + 0.7, 67.3, -4.6, 4.6, ZP0, ZP0 + 5) + box(RACK_BACK + 0.7, 67.3, -4.6, 4.6, ZP1 - 5, ZP1)
    leaf = box(65.6, 66.4, -4.4, 4.4, ZP0 + 4.9, ZP1 - 4.9)       # 0.8 mm leaf spring
    bump = M.hull(box(65.5, 65.7, -4.4, 4.4, PIN_CZ - 4, PIN_CZ + 4) + box(RACK_BACK - 0.3, RACK_BACK - 0.1, -4.4, 4.4, PIN_CZ - 2, PIN_CZ + 2))
    p = back + ends + leaf + bump
    for s in (-1, 1):
        y0, y1 = (3.8, 4.6) if s > 0 else (-4.6, -3.8)
        p += box(61.0, RACK_BACK + 0.7, y0, y1, ZP0, ZP0 + 5) + box(61.0, RACK_BACK + 0.7, y0, y1, ZP1 - 5, ZP1)
    return (p ^ (inner_space() + box(60, 66.5, -5, 5, ZP0, ZP1))).translate([L1, 0, 0])

PARTS = {
    "A1_puente_superior_J1": make_puente,
    "A1_tapa_pivote_J1": make_tapa_pivote,
    "A2_collar_patin_brazo1": make_collar,
    "B1_presor_rigido_cremallera": make_presor_rigido,
    "B2_presor_resorte_cremallera": make_presor_resorte,
}
