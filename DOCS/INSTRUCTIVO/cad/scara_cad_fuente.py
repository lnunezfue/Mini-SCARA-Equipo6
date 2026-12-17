"""
Mini SCARA estilo Epson (paletizador) para micro servos SG90 / MG90S.
3 ejes (J1, J2 rotacionales + Z por piñón-cremallera) + pinza con servo.
Genera STL listos para imprimir (orientados para impresión) y STL de ensamblaje.
Unidades: mm.
"""
import math, os
import numpy as np
import manifold3d as mf
from manifold3d import Manifold as M, CrossSection as CS
import trimesh

mf.set_circular_segments(96)
OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def cylz(cx, cy, r, z0, z1, seg=0):
    return M.cylinder(z1 - z0, r, r, seg).translate([cx, cy, z0])

def cyly(cx, cz, r, y0, y1):
    # cylinder along Y
    c = M.cylinder(y1 - y0, r, r)          # along z, 0..h
    return c.rotate([-90, 0, 0]).translate([cx, y0, cz])   # z->+y

def prism(cs, z0, z1):
    return cs.extrude(z1 - z0).translate([0, 0, z0])

def xz_prism(cs, y0, y1):
    """extrude a CrossSection drawn in (x,z) along y from y0..y1"""
    return cs.extrude(y1 - y0).rotate([90, 0, 0]).translate([0, y1, 0])

def rect(x0, x1, y0, y1):
    return CS.square([x1 - x0, y1 - y0]).translate([x0, y0])

def circ(cx, cy, r):
    return CS.circle(r).translate([cx, cy])

# ---------------------------------------------------------------- SG90 servo
# frame: output shaft on origin pointing +z.  S = 0 is the "seat" face.
# Servo tabs press against the seat block underside (z = -9).
SV_BODY_L, SV_BODY_W = 23.2, 12.6       # cut size (body 22.8 x 12.2 + clearance)
SV_SHAFT_OFF = 5.6                       # body centre is 5.6 mm from shaft (towards -x)
SV_HOLE_SP = 27.8
SEAT_T = 9.0                             # tab-top to seat face

def servo_seat_cuts(big_clear=True, pilot_depth=7):
    bx = -SV_SHAFT_OFF
    c = box(bx - SV_BODY_L / 2, bx + SV_BODY_L / 2, -SV_BODY_W / 2, SV_BODY_W / 2, -SEAT_T - 0.05, 0.05)
    c += cylz(0, 0, 6.6, -SEAT_T - 0.05, 0.05)
    if big_clear:
        c += cylz(0, 0, 19.0, -3.0, 0.05)
    for s in (-1, 1):
        c += cylz(bx + s * SV_HOLE_SP / 2, 0, 0.9, -SEAT_T - 0.05, -SEAT_T + pilot_depth, 24)
    return c

def servo_dummy():
    """visual SG90 for the assembly preview"""
    bx = -SV_SHAFT_OFF
    m = box(bx - 11.4, bx + 11.4, -6.1, 6.1, -SEAT_T - 15.9, -SEAT_T + 4.3)
    m += box(bx - 16.1, bx + 16.1, -6.1, 6.1, -SEAT_T - 2.5, -SEAT_T)
    m += cylz(0, 0, 5.9, -SEAT_T + 4.3, -SEAT_T + 8.3)
    m += cylz(0, 0, 2.4, -SEAT_T + 8.3, -SEAT_T + 11.5)
    return m

# ---------------------------------------------------------------- horn pockets
def arm_slot(ang, L=15.8, r0=3.8, r1=2.6):
    a = math.radians(ang)
    return CS.hull(circ(0, 0, r0) + circ(L * math.cos(a), L * math.sin(a), r1))

def cross_pocket_cs():
    """accepts the double-arm horn or the 4-arm cross horn of SG90 kits"""
    cs = arm_slot(0) + arm_slot(180) + arm_slot(90) + arm_slot(270) + circ(0, 0, 4.3)
    return cs

def single_pocket_cs(direction_deg=-90):
    return arm_slot(direction_deg, L=14.5, r0=3.8, r1=2.6) + circ(0, 0, 4.3)

# ---------------------------------------------------------------- gears
def involute_gear_cs(z, m, pa_deg=20, backlash=0.12, steps=10):
    pa = math.radians(pa_deg)
    rp = z * m / 2; rb = rp * math.cos(pa); ra = rp + m; rf = rp - 1.25 * m
    inv = lambda a: math.tan(a) - a
    half_p = math.pi / (2 * z) - backlash / (2 * rp)
    r_start = max(rb, rf)
    rs = np.linspace(r_start, ra, steps)
    def psi(r):
        al = math.acos(min(1.0, rb / r))
        return half_p + inv(pa) - inv(al)
    pts = []
    for i in range(z):
        th = 2 * math.pi * i / z
        flank_l = [(r, th - psi(r)) for r in rs]
        flank_r = [(r, th + psi(r)) for r in rs[::-1]]
        if rf < r_start:
            flank_l = [(rf, th - psi(r_start))] + flank_l
            flank_r = flank_r + [(rf, th + psi(r_start))]
        for r, a in flank_l + flank_r:
            pts.append((r * math.cos(a), r * math.sin(a)))
        # root arc to next tooth
        a0 = th + psi(r_start); a1 = th + 2 * math.pi / z - psi(r_start)
        for a in np.linspace(a0, a1, 5)[1:-1]:
            pts.append((rf * math.cos(a), rf * math.sin(a)))
    return CS([pts])

def rack_teeth_cs(m, z_from, z_to, x_tip, backlash=0.12):
    """teeth pointing to -x, tips at x_tip, in (x, z) plane"""
    p = math.pi * m
    t = math.tan(math.radians(20))
    hp = p / 4 - backlash / 2
    gaps = []
    # we cut GAPS between teeth from a solid bar; gap centred at k*p + p/2
    k = 0
    zc = z_from + p / 2
    while zc < z_to:
        # gap half-width at pitch = p/2 - hp
        g = p / 2 - hp
        x_root = x_tip + 2.25
        x_pitch = x_tip + 1.0
        poly = [
            (x_tip - 0.5, zc - (g + 1.5 * t)),
            (x_pitch, zc - g),
            (x_root, zc - (g - 1.25 * t)),
            (x_root, zc + (g - 1.25 * t)),
            (x_pitch, zc + g),
            (x_tip - 0.5, zc + (g + 1.5 * t)),
        ]
        gaps.append(CS([poly]))
        zc += p
    out = gaps[0]
    for g in gaps[1:]:
        out += g
    return out

# ================================================================ dimensions
S_BASE = 156.0           # J1 seat (top of base) – v2: +46 mm for the J4 wrist
Z_OFF = S_BASE - 110.0   # shift of every Z height vs v1
L1 = 70.0                # J1 -> J2
S_J2 = S_BASE + 12.0     # top of arm 1 = J2 seat
L2 = 60.0                # J2 -> Z axis
MOD = 1.0
PIN_Z = 44
PIN_R = PIN_Z * MOD / 2
RACK_TIP_X = -4.5        # rack local
PIN_CX = L2 + RACK_TIP_X + 1.0 - PIN_R - 0.2    # arm2 local x of Z-servo shaft
ARM2_FLOOR = S_J2 + 6.0  # 108
PIN_CZ = ARM2_FLOOR + PIN_R + 1 + 1.0          # 132
ARM2_TOP = PIN_CZ + PIN_R + 1 + 1.0            # 156
RACK_LEN = 165.0   # v2.2: +25 mm arriba para que la pinza llegue con margen a la mesa

# ================================================================ BASE (orange)
def base_footprint():
    return CS.hull(circ(0, 0, 28) + rect(-50, 0, -28, 28))

def make_base():
    fp = base_footprint()
    outer = prism(fp, 0, S_BASE)
    skirt = M.hull(prism(fp.offset(8, mf.JoinType.Round), 0, 2) + prism(fp, 9.99, 10))
    body = outer + skirt
    # cavity (open bottom)
    body -= prism(fp.offset(-2.5, mf.JoinType.Round), -1, S_BASE - SEAT_T)
    # J1 servo seat
    body -= servo_seat_cuts(True).translate([0, 0, S_BASE])
    # cable hole to tower + rear cable slot
    body -= cylz(-38, 0, 5, S_BASE - 10, S_BASE + 1)
    body -= box(-51, -46, -7, 7, -1, 12)
    # mounting holes
    for (x, y) in [(-54, 28), (-54, -28)] + [(32.5 * math.cos(math.radians(a)), 32.5 * math.sin(math.radians(a))) for a in (50, -50)]:
        body -= cylz(x, y, 1.7, -1, 3, 32)
        body -= cylz(x, y, 3.6, 2, 14, 48)
    # alignment lip for tower
    groove = box(-51, -25.75, -29, 29, S_BASE - 2, S_BASE + 1) - box(-47.25, -28.75, -25.25, 25.25, S_BASE - 3, S_BASE + 2)
    body -= groove
    return body

def make_tower():
    prof = CS([[(-50, -2), (-26, -2), (-26, 26), (-33, 40), (-50, 40)]])
    outer = xz_prism(prof, -28, 28)
    inner_cs = prof.offset(-2.5, mf.JoinType.Miter) + rect(-47.5, -28.5, -3, 5)
    t = outer - xz_prism(inner_cs, -25.5, 25.5)
    t -= cyly(-38, 33, 5, -30, 30).rotate([0, 0, 0])  # through hole sides? (cable)
    # decorative cap screws on top
    for y in (-18, 18):
        t += cylz(-42, y, 2.2, 39.5, 41)
    return t.translate([0, 0, S_BASE])


# ================================================================ RISER for an already printed v1 base (110 mm)
RISER_H = Z_OFF   # 46 mm
BASE_HOLES = [(-54, 28), (-54, -28)] + [(32.5 * math.cos(math.radians(a)), 32.5 * math.sin(math.radians(a))) for a in (50, -50)]
def make_riser():
    fp = base_footprint().offset(8, mf.JoinType.Round)
    r = prism(fp, 0, RISER_H)
    r -= prism(fp.offset(-3, mf.JoinType.Round), -1, RISER_H - 3)          # hollow, open bottom
    for (x, y) in BASE_HOLES:                                              # base screws (M3 + nut underneath)
        r -= cylz(x, y, 1.7, RISER_H - 4, RISER_H + 1, 32)
    ears = [(-70, 30), (-70, -30), (30, 46), (30, -46)]
    for (x, y) in ears:                                                    # board screws
        e = M.hull(cylz(x, y, 7, 0, 5) + cylz(x * 0.82, y * 0.82, 7, 0, 5))
        r += e
        r -= cylz(x, y, 1.7, -1, 6, 32)
    r -= prism(fp.offset(-3, mf.JoinType.Round), -1, RISER_H - 3)          # keep the inside clear of the ears
    r -= box(-70, -50, -8, 8, -1, 14)                                      # rear opening for cables
    return r


# ================================================================ POTENTIOMETER MOUNTS (lab de dinámica)
# 16 mm rotary pot (B10K): body Ø16.5 x 10, bushing M7 x 7, shaft Ø6 x 15-20
POT_R = 8.6
def make_pot_j1_bridge():
    """bridge glued on the tower top; pot sits on top, shaft down to the J1 coupler"""
    zt = S_BASE + 40.0                                       # tower top
    b = box(-49, -34, -12, 12, zt, zt + 6)                   # pad on the tower
    b += box(-42, 0, -7, 7, zt, zt + 6)                      # beam
    b += cylz(0, 0, POT_R + 2.2, zt, zt + 12)                # cup
    b -= cylz(0, 0, POT_R, zt + 6, zt + 13)                  # pot body seat
    b -= cylz(0, 0, 3.65, zt - 1, zt + 7)                    # bushing hole Ø7.3
    b -= box(-POT_R - 2.5, -POT_R + 0.5, -1.6, 1.6, zt + 6, zt + 13)   # anti-rotation tab slot
    return b
def make_pot_j1_coupler():
    c = cylz(0, 0, 2.9, S_J2 - 6, S_J2 + 0.01)               # peg into the J1 screw hole of arm 1
    c += cylz(0, 0, 6, S_J2, S_J2 + 18)
    c -= cylz(0, 0, 3.05, S_J2 + 4, S_J2 + 19)               # Ø6.1 socket for the pot shaft
    return c
def make_pot_z_bracket():
    """block that fits the arm-2 front wall; pot coaxial with the pinion (world coords)"""
    X = L1 + PIN_CX
    blk = box(X - 13, X + 13, -28, -12, PIN_CZ - 13, PIN_CZ + 13)
    blk -= prism(arm2_footprint().translate([L1, 0]), S_J2 - 1, ARM2_TOP + 4)
    blk += cyly(X, PIN_CZ, POT_R + 2.2, -34, -26)
    blk -= cyly(X, PIN_CZ, POT_R, -35, -28)                   # pot body seat (pot outside)
    blk -= cyly(X, PIN_CZ, 3.65, -29, -10)                   # bushing + shaft channel
    blk -= box(X - 1.6, X + 1.6, -35, -28, PIN_CZ + POT_R - 0.5, PIN_CZ + POT_R + 2.5)
    return blk
def make_pot_z_coupler():
    """glued on the pinion front face, inside arm 2"""
    X = L1 + PIN_CX
    c = cyly(X, PIN_CZ, 7, -12.5, -3)
    c -= cyly(X, PIN_CZ, 3.05, -13, -5)
    return c

# ================================================================ ARM 1 (white)
def make_arm1():
    fp = circ(0, 0, 23) + circ(L1, 0, 23) + rect(0, L1, -15, 15)
    a = prism(fp, S_BASE + 1, S_J2)
    a += prism(CS.circle(23) - CS.circle(19), S_BASE, S_BASE + 1.01)   # sliding foot ring
    # pod for J2 servo (hangs below)
    bx = L1 - SV_SHAFT_OFF
    cav = (bx - 16.4, bx + 16.4, -6.5, 6.5)
    pod_bot = S_J2 - SEAT_T - 20
    a += box(cav[0] - 2.5, cav[1] + 2.5, cav[2] - 2.5, cav[3] + 2.5, pod_bot, S_J2 - 1)
    a -= box(*cav, pod_bot - 1, S_J2 - SEAT_T)
    a -= servo_seat_cuts(True).translate([L1, 0, S_J2])
    # J1 horn pocket + screw access
    a -= prism(cross_pocket_cs(), S_BASE - 1, S_BASE + 4)
    a -= cylz(0, 0, 3.0, S_BASE - 1, S_J2 + 1)
    # lightening + style groove on top
    a -= prism(CS.hull(circ(26, 0, 6) + circ(44, 0, 6)), S_J2 - 1.0, S_J2 + 1)
    return a

# ================================================================ ARM 2 (white) – local x from J2
def arm2_footprint():
    return CS.hull(circ(0, 0, 23) + rect(8, 52, -10, 36) + circ(L2, 0, 12))

def make_arm2():
    fp = arm2_footprint()
    a = prism(fp, S_J2, ARM2_TOP)
    inner = fp.offset(-2.5, mf.JoinType.Round)
    a -= prism(inner, ARM2_FLOOR, ARM2_TOP + 1)
    # Z-servo mounting wall (servo shaft points -y)
    wall = box(10, 46, 3.5, 12.5, ARM2_FLOOR - 0.1, ARM2_TOP) ^ prism(inner, ARM2_FLOOR - 0.2, ARM2_TOP)
    a += wall
    seat = servo_seat_cuts(False).rotate([90, 0, 0]).translate([PIN_CX, 3.5, PIN_CZ])
    a -= seat
    # v2: open the slot upward (body + gear hump) so the servo drops in from the top
    bx0 = PIN_CX - SV_SHAFT_OFF - SV_BODY_L / 2
    a -= box(bx0, PIN_CX + 6.3, 3.3, 12.7, PIN_CZ - SV_BODY_W / 2, ARM2_TOP + 1)
    # J2 horn pocket + access
    a -= prism(cross_pocket_cs(), S_J2 - 1, S_J2 + 4)
    a -= cylz(0, 0, 3.0, S_J2 - 1, ARM2_FLOOR + 1)
    # rack guide in the floor
    a -= box(L2 - 4.8, L2 + 4.8, -3.8, 3.8, S_J2 - 1, ARM2_FLOOR + 1)
    # screwdriver access for servo tabs (+y wall) & pinion horn screw (-y wall)
    bx = PIN_CX - SV_SHAFT_OFF
    for s in (-1, 1):
        a -= cyly(bx + s * SV_HOLE_SP / 2, PIN_CZ, 2.2, 30, 40)
    a -= cyly(PIN_CX, PIN_CZ, 3.2, -30, -5)        # v2.1: through the front wall (pinion screw + Z potentiometer)
    # servo cable exit
    a -= cyly(22, ARM2_TOP - 9, 4, 30, 40)
    return a.translate([L1, 0, 0])

def make_lid():
    fp = arm2_footprint()
    l = prism(fp, ARM2_TOP, ARM2_TOP + 3)
    # v2.4: holgura 0.45 mm por lado (antes 0.25), esquinas redondeadas R1.5 para no chocar
    # con el redondeo de las esquinas interiores del brazo, y chaflán de entrada abajo
    LID_GAP, RING_T, RING_H = 0.45, 1.7, 2.6
    def ring_outer(extra):
        o = 2.5 + LID_GAP + extra
        return fp.offset(-o - 1.5, mf.JoinType.Round).offset(1.5, mf.JoinType.Round)
    inner = fp.offset(-2.5 - LID_GAP - RING_T, mf.JoinType.Round)
    l += prism(ring_outer(0.0) - inner, ARM2_TOP - RING_H + 0.6, ARM2_TOP)
    l += prism(ring_outer(0.5) - inner, ARM2_TOP - RING_H, ARM2_TOP - RING_H + 0.6)   # chaflán
    sleeve = box(L2 - 6.8, L2 + 6.8, -5.8, 5.8, ARM2_TOP - 8, ARM2_TOP)
    l += sleeve
    l -= box(L2 - 4.8, L2 + 4.8, -3.8, 3.8, ARM2_TOP - 9, ARM2_TOP + 4)
    # decorative strip
    l -= prism(CS.hull(circ(-6, 12, 2) + circ(-6, -12, 2)), ARM2_TOP + 2.4, ARM2_TOP + 4)
    return l.translate([L1, 0, 0])

# ================================================================ Z drive
def make_pinion():
    """local: axis z, pocket face at z=0"""
    g = prism(involute_gear_cs(PIN_Z, MOD), 0, 6)
    g -= prism(cross_pocket_cs(), -1, 2.5)
    g -= cylz(0, 0, 2.8, -1, 7)
    # lightening holes
    for i in range(4):
        a = math.radians(45 + 90 * i)
        g -= cylz(14 * math.cos(a), 14 * math.sin(a), 2.3, 2.6, 7)
    return g

def pinion_assembled():
    # pocket face (+z local) must face +y (servo side) -> rotate so local z -> +y
    g = make_pinion().rotate([0, 0, 5.5]).rotate([-90, 0, 0])            # z -> +y ; occupies y 0..6, pocket face y=0
    g = g.mirror([0, 1, 0]).translate([0, 3, 0])     # pocket face at y=+3, body y -3..3
    g = g.rotate([0, 0, 0])
    return g.translate([L1 + PIN_CX, 0, PIN_CZ])

TEETH_FROM, TEETH_TO = 36.0, 135.0
def make_rack():
    """local: axis along z, bottom at z=0, centred on x=y=0, teeth face -x"""
    r = box(-4.5, 4.5, -3.5, 3.5, 0, RACK_LEN)
    gaps = rack_teeth_cs(MOD, TEETH_FROM, TEETH_TO, RACK_TIP_X)
    r -= xz_prism(gaps, -4, 4)
    # end stop at the top (keeps rack from falling through)
    r += box(-6.8, 6.8, -3.5, 3.5, RACK_LEN - 6, RACK_LEN)
    return r

# ================================================================ WRIST J4 (local: seat face z=0, shaft points -z, U axis = rack axis)
W_SOCK = 34.0            # wrist-local z of the socket floor (rack bottom rests here)
W_GAP = 0.6              # gap between wrist plate and gripper top
def make_wrist():
    """v2.3: holguras amplias para clones de SG90 (cuerpo hasta 23,6 x 12,8 mm, orejas 33 mm, alto 25,5 mm)"""
    XL, XR = -26.2, 15.0                                             # extremos de la pieza
    w = box(XL, XR, -9.5, 9.5, 0, 9)                                 # placa base
    sx0, sx1, sy1 = -SV_SHAFT_OFF - 11.8 - 0.4, 7.0, 6.4 + 0.5
    w -= box(sx0, sx1, -11, sy1, -1, 10)
    w -= M.hull(box(sx0 - 0.6, sx1 + 0.6, -11, sy1 + 0.6, -1, 0) + box(sx0, sx1, -11, sy1, -1, 0.8))   # chaflán (pata de elefante)
    w -= M.hull(box(sx0 - 0.5, sx1 + 0.5, -11, sy1 + 0.5, 8.6, 10) + box(sx0, sx1, -11, sy1, 8.1, 10)) # chaflán de entrada arriba
    for sx in (-1, 1):
        w -= cylz(-SV_SHAFT_OFF + sx * SV_HOLE_SP / 2, 0, 0.95, 2, 10, 24)
    w += box(XL, XL + 3.0, -9.5, 9.5, 9, 33)                         # postes
    w += box(XR - 3.0, XR, -9.5, 9.5, 9, 33)
    w += box(XL, XR, -5.0, 5.0, 29.5, 33)                            # puente superior
    for sx in (-1, 1):
        w -= cylz(-SV_SHAFT_OFF + sx * SV_HOLE_SP / 2, 0, 2.8, 29, 34)
    w += box(-7.0, 7.0, -6.0, 6.0, 33, W_SOCK + 13)                  # encastre de la cremallera
    w -= box(-4.85, 4.85, -3.85, 3.85, W_SOCK, W_SOCK + 14)
    w -= cylz(XL + 1.5, 0, 3.4, 12, 27)                              # muesca para el cable
    return w

def wrist_servo_frame(m):
    """servo-frame object (shaft +z at seat) -> wrist local (shaft -z)"""
    return m.rotate([180, 0, 0])

# ================================================================ GRIPPER (local: top face z=4, U axis at x=y=0)
G_PIV = (-16.0, -16.0)   # (x,z) servo shaft
def horn2_pocket_cs():
    return CS.hull(circ(-15.8, 0, 2.6) + circ(15.8, 0, 2.6) + circ(0, 0, 4.3))
def make_gripper_body():
    g = box(-38, 17, 0, 9, -28, 4)                       # servo plate
    g += box(-20, 19, -6.5, 9, -2, 4)                    # v2: top plate with the J4 horn pocket
    g += box(11, 17, -6.5, 9, -48, 4)                     # fixed finger
    g += box(9, 11, -6.5, 9, -48, -36)                    # finger pad
    for zz in np.arange(-47, -36, 2.0):
        g -= box(8.5, 9.4, -7, 10, zz, zz + 0.8)
    g -= prism(horn2_pocket_cs(), 0, 5)                  # 2-arm horn of the wrist servo
    g -= cylz(0, 0, 2.8, -29, 5)                          # horn screw + screwdriver channel
    seat = servo_seat_cuts(False).rotate([90, 0, 0]).translate([G_PIV[0], 0, G_PIV[1]])
    g -= seat
    g -= box(-36, -32, -1, 10, -24, -8)
    return g

# gripper local -> rack-bottom frame
G_DROP = W_SOCK + W_GAP + 4.0      # gripper local origin is this far below the rack bottom
def make_finger():
    """local: axis z, pocket face at z=0, finger hanging to -y (later mapped)"""
    px, pz = 0, 0
    cs = CS.hull(circ(0, 0, 6.8) + rect(-5, 5, -32, -24))       # in (x, y=down)
    cs += rect(5, 7, -32, -20)                                # pad (toward +x)
    f = prism(cs, 0, 6)
    for yy in np.arange(-31, -20, 2.0):
        f -= box(6.6, 7.5, yy, yy + 0.8, -1, 7)
    f -= prism(single_pocket_cs(-90), -1, 4)
    f -= cylz(0, 0, 2.8, -1, 7)
    return f

def finger_assembled():
    f = make_finger()
    # local (x, y, z) -> global: x->x, y->z, z (pocket normal) -> -y with pocket face at y=-0.5
    f = f.rotate([90, 0, 0])            # y->z, z->-y : body y 0..-6, pocket face at y=0
    f = f.translate([0, -0.5, 0])
    return f.translate([G_PIV[0], 0, G_PIV[1]])

# ================================================================ build
def to_trimesh(m):
    mesh = m.to_mesh()
    v = np.array(mesh.vert_properties)[:, :3]
    f = np.array(mesh.tri_verts)
    return trimesh.Trimesh(v, f, process=False)

def lay_flat(m, rot=None):
    if rot is not None:
        m = m.rotate(rot)
    (x0, y0, z0, x1, y1, z1) = m.bounding_box()
    return m.translate([-(x0 + x1) / 2, -(y0 + y1) / 2, -z0])

def assembly(ZB=None, q4=0.0):
    if ZB is None: ZB = 84.0 - math.pi + Z_OFF
    X = L1 + L2
    def low(m):   # wrist output (rotates with J4) -> world
        return m.rotate([0, 0, q4]).translate([X, 0, ZB - G_DROP])
    d = {
        "base": (make_base(), "orange"), "torre": (make_tower(), "orange"),
        "brazo1": (make_arm1(), "white"), "brazo2": (make_arm2(), "white"), "tapa_brazo2": (make_lid(), "white"),
        "pinon_z": (pinion_assembled(), "gray"), "cremallera_z": (make_rack().translate([X, 0, ZB]), "dark"),
        "muneca": (make_wrist().translate([X, 0, ZB - W_SOCK]), "white"),
        "pinza_cuerpo": (low(make_gripper_body()), "white"), "pinza_dedo": (low(finger_assembled()), "white"),
        "servo1": (servo_dummy().translate([0, 0, S_BASE]), "blue"),
        "servo2": (servo_dummy().translate([L1, 0, S_J2]), "blue"),
        "servo3": (servo_dummy().rotate([90, 0, 0]).translate([L1 + PIN_CX, 3.5, PIN_CZ]), "blue"),
        "servo4": (wrist_servo_frame(servo_dummy()).translate([X, 0, ZB - W_SOCK]), "blue"),
        "servo5": (low(servo_dummy().rotate([90, 0, 0]).translate([G_PIV[0], 0, G_PIV[1]])), "blue"),
    }
    return d

def main():
    asm = assembly()
    names = list(asm)
    print("== interference check (vol mm^3) ==")
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            v = (asm[names[i]][0] ^ asm[names[j]][0]).volume()
            if v > 0.5:
                print(f"  {names[i]:14s} x {names[j]:14s}: {v:8.1f}")
    os.makedirs(os.path.join(OUT, "ensamble"), exist_ok=True)
    for f in os.listdir(os.path.join(OUT, "ensamble")): os.remove(os.path.join(OUT, "ensamble", f))
    for k, (m, c) in asm.items():
        to_trimesh(m).export(os.path.join(OUT, "ensamble", f"{k}.stl"))
    printable = {
        "01_base_naranja": lay_flat(make_base(), [180, 0, 0]),
        "02_torre_naranja": lay_flat(make_tower()),
        "03_brazo1_blanco": lay_flat(make_arm1(), [180, 0, 0]),
        "04_brazo2_blanco": lay_flat(make_arm2()),
        "05_tapa_brazo2_blanco": lay_flat(make_lid(), [180, 0, 0]),
        "06_pinon_z_m1_44d": lay_flat(make_pinion(), [180, 0, 0]),
        "07_cremallera_z": lay_flat(make_rack(), [90, 0, 0]),
        "08_pinza_cuerpo": lay_flat(make_gripper_body(), [-90, 0, 0]),
        "09_pinza_dedo_movil": lay_flat(make_finger(), [180, 0, 0]),
        "11_muneca_j4_blanco": lay_flat(make_wrist()),
        "12_elevador_base_v1_naranja": lay_flat(make_riser(), [180, 0, 0]),
        "13_soporte_pot_J1": lay_flat(make_pot_j1_bridge()),
        "14_acople_pot_J1": lay_flat(make_pot_j1_coupler()),
        "15_soporte_pot_Z": lay_flat(make_pot_z_bracket(), [90, 0, 0]),
        "16_acople_pot_Z": lay_flat(make_pot_z_coupler(), [-90, 0, 0]),
    }
    d = os.path.join(OUT, "stl_imprimir"); os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if not f.startswith("10_"): os.remove(os.path.join(d, f))
    for k, m in printable.items():
        tm = to_trimesh(m)
        tm.export(os.path.join(d, f"{k}.stl"))
        b = m.bounding_box()
        print(f"{k:28s} {b[3]-b[0]:6.1f} x {b[4]-b[1]:6.1f} x {b[5]-b[2]:6.1f}  vol {m.volume()/1000:6.1f} cm3  watertight={tm.is_watertight}  genus={m.genus()}")

if __name__ == "__main__":
    main()
