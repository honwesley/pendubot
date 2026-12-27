"""Pendubot CAD generator. Writes STEP files that open in Onshape.

    pip install cadquery
    python build_cad.py            # writes ./step, mass_properties.csv

Units mm. SOURCE of every dimension is tagged:
  [GIVEN]   Wesley's prompt file / portfolio page
  [STD]     published standard size for the part type
  [ASSUMED] chosen here so the mechanism fits together. NOT a measured value.

Frame of the finished assembly: origin at the shoulder (motor) axis on the back face
of link 1. +X right, +Z up, +Y from the arm back toward the motor.
Built upright: q1 = q2 = 0. Positive q1, q2 are right-handed rotations about +Y
(up toward +X), the same as matlab/params.m.
"""
import csv, math, os, re, sys
import cadquery as cq
from cadquery import Workplane as W, Location as L, Vector as V

IN = 25.4
# ---------------- links ----------------
L_CC   = 11*IN     # [GIVEN] 11 in, read as joint center to joint center (l1 in params.m)
LINK_W = 2*IN      # [GIVEN]
LINK_T = 0.25*IN   # [GIVEN]
PILOT_D = 24.0     # [ASSUMED] center hole at each link end
BC_D    = 36.0     # [ASSUMED] 4 x M4 flat-head bolt circle at each link end
M4_CLR, M4_TAP, M4_CSK = 4.5, 3.3, 8.96   # [STD]
FIT = 0.05         # [ASSUMED] diametral clearance on pilots
# ---------------- elbow ----------------
BRG_ID, BRG_OD, BRG_W = 8.0, 16.0, 5.0    # [STD] size 688ZZ; choice of size [ASSUMED]
FLG_D, FLG_T = 50.0, 6.0                  # [ASSUMED] flanges bolted to the links
GAP   = 8.0        # [ASSUMED] link 1 front face to link 2 back face
HSG_L = 20.0       # [ASSUMED] housing depth behind link 1
STO_R, STO_L, STO_D = 21.5, 50.0, 6.0     # [ASSUMED] encoder 2 standoffs, M3
CPL_D, CPL_L = 19.0, 25.0                 # [ASSUMED] flexible coupling 8 to 6 mm
# ---------------- encoders (placeholder envelopes) ----------------
ENC_D, ENC_L, ENC_SH, ENC_BC, ENC_PIL = 36.0, 30.0, 6.0, 28.0, 20.0   # [ASSUMED]
ENC_PLATE_T = 5.0                         # [ASSUMED]
# ---------------- motor (placeholder envelope) ----------------
MOT_F, MOT_SQ, MOT_PIL, MOT_SH = 86.0, 69.6, 73.0, 14.0   # [STD] NEMA 34 face; frame size [ASSUMED]
MOT_L, MOT_FT, MOT_SHL = 90.0, 10.0, 36.0 # [ASSUMED] body length, flange, shaft length
HUB_D, HUB_L = 46.0, 30.0                 # [ASSUMED] split clamp hub on motor shaft
# ---------------- stand ----------------
FP_Z, FP_S, FP_T = 34.0, 124.0, 10.0      # [ASSUMED] motor plate: distance behind link 1, size, thickness
ROD_XY, ROD_D, ROD_L = 52.0, 16.0, 130.0  # [ASSUMED]
BP_H = 200.0                              # [ASSUMED] back plate height
POST, POST_T = 3*IN, 0.25*IN              # [ASSUMED] 3 x 3 x 1/4 in square tube
AXIS_H = 620.0                            # [ASSUMED] shoulder axis above base; arm reach is 584.2
BASE_X, BASE_Y, BASE_T = 400.0, 380.0, 0.5*IN  # [ASSUMED]
BASE_FRONT = -80.0
ANG, ANG_T, ANG_LEN = 2*IN, 0.25*IN, 70.0 # [ASSUMED] base angles
M6_CLR, M6_TAP = 6.6, 5.0                 # [STD]

# Everything is modelled with the joint axes along local +Z and "down" along local +Y,
# then the whole assembly is turned so +Z(local) = +Y(final).
def cyl(d, h, z=0, x=0, y=0): return W("XY").workplane(offset=z).center(x, y).circle(d/2).extrude(h)
def box(x, y, z, z0=0, cx=0, cy=0): return W("XY").box(x, y, z, centered=(True, True, False)).translate((cx, cy, z0))
def holes(b, d, pts, z0=-500, h=1000):
    return b.cut(W("XY").workplane(offset=z0).pushPoints(pts).circle(d/2).extrude(h))
def polar(r, n, a0=0): return [(r*math.cos(math.radians(a0+360*i/n)), r*math.sin(math.radians(a0+360*i/n))) for i in range(n)]
def square(s): return [(sx*s/2, sy*s/2) for sx in (1,-1) for sy in (1,-1)]
P4 = polar(BC_D/2, 4, 45)

def link():
    """Both links are this one part. Axis of the inner joint at the origin, z = -T..0, far joint at y = -L_CC."""
    b = W("XY").center(0, -L_CC/2).slot2D(L_CC+LINK_W, LINK_W, 90).extrude(LINK_T).translate((0,0,-LINK_T))
    cone_h = (M4_CSK-M4_CLR)/2
    for oy in (0, -L_CC):
        b = b.cut(cyl(PILOT_D, 50, -25, 0, oy))
        for x, y in P4:
            b = b.cut(cyl(M4_CLR, 50, -25, x, y+oy))
            b = b.cut(cq.Workplane(obj=cq.Solid.makeCone(M4_CSK/2, M4_CLR/2, cone_h, V(x, y+oy, -LINK_T), V(0,0,1))))
    return b

def flat_screw(d, head, length):   # top of head at z=0, points +z
    h = (head-d)/2 - 0.02
    s = cyl(d, length-h, h).union(cq.Workplane(obj=cq.Solid.makeCone(head/2-0.05, d/2, h)))
    return s
def cap_screw(d, length):          # seat at z=0, shank +z, head -z
    dk = {3:5.5, 4:7, 5:8.5, 6:10}[d]
    return cyl(d, length).union(cyl(dk, d, -d)).cut(W("XY").workplane(offset=-d).polygon(6, d*0.95).extrude(d*0.5))

def shoulder_hub():   # z=0 at link 1 back face
    b = cyl(FLG_D, 8).union(cyl(PILOT_D-FIT, 6, -6)).union(cyl(HUB_D, HUB_L-8, 8))
    b = b.cut(cyl(MOT_SH, 100, 1.0))
    b = holes(b, M4_TAP, P4, -1, 9)
    b = b.cut(W("XY").box(40, 1.5, HUB_L-10, centered=(False, True, False)).translate((0, 0, 10)))
    x, z = 16, 20
    cr = lambda d, y0, y1: cq.Workplane(obj=cq.Solid.makeCylinder(d/2, y1-y0, V(x, y0, z), V(0,1,0)))
    return b.cut(cr(4.2, -40, 0)).cut(cr(5.5, 0, 40)).cut(cr(9.5, 9, 40))

def elbow_housing():
    b = cyl(PILOT_D-FIT, 6, -6).union(cyl(FLG_D, FLG_T)).union(cyl(28, HSG_L))
    b = b.cut(cyl(13, 100, -50)).cut(cyl(BRG_OD, BRG_W, -6)).cut(cyl(BRG_OD, BRG_W, HSG_L-BRG_W))
    b = holes(b, M4_TAP, P4, -1, 8)
    return holes(b, 2.5, polar(STO_R, 4), -1, 8)

SHAFT_END = 43.0
def elbow_shaft():    # placed in link 1 z-coordinates
    zb = -LINK_T-GAP
    b = cyl(PILOT_D-FIT, 3, zb-3).union(cyl(FLG_D, FLG_T, zb))
    b = b.union(cyl(10, (-6)-(zb+FLG_T), zb+FLG_T)).union(cyl(BRG_ID, SHAFT_END+6, -6))
    return holes(b, M4_TAP, P4, zb-1, FLG_T+2)

def bearing():
    return (cyl(BRG_OD, BRG_W).cut(cyl(BRG_ID, 99, -9))
            .cut(cyl(13.4, 0.4).cut(cyl(10.6, 9, -1))).cut(cyl(13.4, 0.4, BRG_W-0.4).cut(cyl(10.6, 9, 0))))
def shim():   return cyl(11, 1).cut(cyl(BRG_ID, 9, -1))
def collar(): return cyl(18, 9).cut(cyl(BRG_ID, 99, -9)).cut(box(20, 1.2, 9, 0, 10))
def coupling():
    return cyl(CPL_D, CPL_L).cut(cyl(8, CPL_L/2)).cut(cyl(ENC_SH, CPL_L/2, CPL_L/2)).cut(cyl(9, 5, CPL_L/2-2.5)) \
        .cut(cyl(CPL_D+1, 1, 10.5).cut(cyl(13, 99))).cut(cyl(CPL_D+1, 1, 13.5).cut(cyl(13, 99)))
def standoff():
    return cyl(STO_D, STO_L).union(cyl(3, 5, -5)).cut(cyl(2.5, 10, STO_L-10))
def encoder_plate():
    b = cyl(FLG_D, ENC_PLATE_T).cut(cyl(ENC_PIL+FIT, 99, -9))
    return holes(holes(b, 3.4, polar(STO_R, 4)), 3.4, polar(ENC_BC/2, 3, 90))
def encoder_body():   # z=0 mounting face, body +z
    b = cyl(ENC_D, ENC_L).union(cyl(ENC_PIL, 3, -3)).union(box(10, 8, 6, 14, 0, ENC_D/2+2))
    return holes(b.cut(cyl(ENC_SH+0.6, 15, -4)), 2.5, polar(ENC_BC/2, 3, 90), -1, 8)
def encoder_shaft(): return cyl(ENC_SH, 25)          # 15 mm outside, 10 mm inside the encoder

def motor_body():     # z=0 mounting face, body +z
    b = box(MOT_F, MOT_F, MOT_FT).edges("|Z").fillet(4).union(cyl(MOT_F, MOT_L-MOT_FT, MOT_FT)).union(cyl(MOT_PIL, 3, -3))
    b = b.union(box(30, 16, 14, 60, 0, -MOT_F/2-2))
    return holes(holes(b.cut(cyl(MOT_SH+0.6, 200, -9)), 6.6, square(MOT_SQ), -1, MOT_FT+1), 2.5, polar(ENC_BC/2, 3, 90), MOT_L-8, 20)
def motor_shaft():    # rear journal reaches 10 mm into encoder 1
    return cyl(MOT_SH, MOT_SHL+MOT_L-2, -MOT_SHL).union(cyl(ENC_SH, 12, MOT_L-2))
def encoder1_body():  # same envelope as encoder 2, no pilot, bolted from its rim side to the motor
    b = cyl(ENC_D, ENC_L).cut(cyl(ENC_SH+0.6, 12, -1)).union(box(10, 8, 6, 14, 0, ENC_D/2+2))
    return b

def motor_plate():
    b = box(FP_S, FP_S, FP_T).edges("|Z").fillet(6).cut(cyl(MOT_PIL+0.2, 99, -9))
    return holes(holes(b, M6_TAP, square(MOT_SQ)), M6_CLR, square(2*ROD_XY))
def rod():
    return cyl(ROD_D, ROD_L).cut(cyl(M6_TAP, 18)).cut(cyl(M6_TAP, 18, ROD_L-18))
PZ = [-40, 40, 110]    # local y of back plate / post screws
def back_plate():      # z=0 front face
    b = box(FP_S, BP_H, FP_T, 0, 0, BP_H/2-FP_S/2).edges("|Z").fillet(6)
    return holes(holes(b, M6_CLR, square(2*ROD_XY)), M6_CLR, [(sx*22, y) for sx in (1,-1) for y in PZ])
Z_BP = FP_Z+FP_T+ROD_L; Z_POST = Z_BP+FP_T; Z_PC = Z_POST+POST/2
def post():            # placed: along local y from -62 to AXIS_H
    ylen = AXIS_H+FP_S/2
    o = W("XY").box(POST, ylen, POST).cut(W("XY").box(POST-2*POST_T, ylen+2, POST-2*POST_T)).translate((0, (AXIS_H-FP_S/2)/2, 0))
    o = holes(o, M6_TAP, [(sx*22, y) for sx in (1,-1) for y in PZ], -POST/2-1, POST_T+2)
    yb = AXIS_H-30
    for s in (22, -22):
        o = o.cut(cyl(M6_TAP, 200, -100, s, yb))
        o = o.cut(cq.Workplane(obj=cq.Solid.makeCylinder(M6_TAP/2, 200, V(-100, yb, s), V(1,0,0))))
    return o
SIDES = [0, 90, 180, 270]
def angle():           # corner at origin, legs +x (on base) and -y (on post), length along z
    b = W("XY").polyline([(0,0),(ANG,0),(ANG,-ANG_T),(ANG_T,-ANG_T),(ANG_T,-ANG),(0,-ANG)]).close().extrude(ANG_LEN).translate((0,0,-ANG_LEN/2))
    for s in (22,-22):
        b = b.cut(cq.Workplane(obj=cq.Solid.makeCylinder(M6_CLR/2, 40, V(-10,-30,s), V(1,0,0))))
        b = b.cut(cq.Workplane(obj=cq.Solid.makeCylinder(M6_CLR/2, 40, V(30,-20,s), V(0,1,0))))
    return b
PCB_X, PCB_Z, PCB_PTS = 145.0, 235.0, square(70)
def base():            # placed: top face at local y = AXIS_H
    b = W("XZ").box(BASE_X, BASE_Y, BASE_T, centered=(True, True, False)).edges("|Y").fillet(12)
    b = b.translate((0, AXIS_H+BASE_T, BASE_FRONT+BASE_Y/2))
    def yh(d, x, z): return cq.Workplane(obj=cq.Solid.makeCylinder(d/2, 60, V(x, AXIS_H-20, z), V(0,1,0)))
    for a in SIDES:
        c, s = round(math.cos(math.radians(a))), round(math.sin(math.radians(a)))
        for t in (22,-22):
            r = POST/2+30
            b = b.cut(yh(M6_TAP, r*c - t*s, Z_PC + r*s + t*c))
    for sx in (1,-1):
        for z in (BASE_FRONT+20, BASE_FRONT+BASE_Y-20): b = b.cut(yh(9, sx*(BASE_X/2-20), z))
    for x, z in PCB_PTS: b = b.cut(yh(2.5, PCB_X+x, PCB_Z+z))
    return b
def pcb():             # controller board envelope, thickness along z
    return holes(box(80, 80, 1.6), 3.2, PCB_PTS)
def pcb_standoff(): return cyl(6, 12).union(cyl(3, 6, -6)).cut(cyl(2.5, 6, 6))

AL, ST, SS = 2.70e-3, 7.85e-3, 8.0e-3   # g/mm^3 handbook
AL7 = 2.81e-3
# name: (builder, density, kind, material)
PARTS = {
 "link":                 (link, AL, "machined", "6061-T6"),
 "shoulder_hub":         (shoulder_hub, AL, "machined", "6061-T6"),
 "elbow_housing":        (elbow_housing, AL, "machined", "6061-T6"),
 "elbow_shaft":          (elbow_shaft, AL7, "machined", "7075-T6"),
 "shaft_shim":           (shim, ST, "hardware", "steel"),
 "encoder2_plate":       (encoder_plate, AL, "machined", "6061-T6"),
 "motor_plate":          (motor_plate, AL, "machined", "6061-T6"),
 "motor_rod":            (rod, AL, "machined", "6061-T6"),
 "back_plate":           (back_plate, AL, "machined", "6061-T6"),
 "post":                 (post, AL, "machined", "6061-T6 tube"),
 "base_angle":           (angle, AL, "machined", "6061-T6 angle"),
 "base_plate":           (base, AL, "machined", "6061-T6"),
 "bearing_688":          (bearing, 7.0e-3, "purchased", "steel"),
 "shaft_collar_8mm":     (collar, ST, "purchased", "steel"),
 "standoff_M3x50":       (standoff, AL, "purchased", "aluminum"),
 "coupling_PLACEHOLDER": (coupling, AL, "placeholder", "aluminum guess"),
 "encoder1_PLACEHOLDER": (encoder1_body, 2.0e-3, "placeholder", "2.0 g/cc guess"),
 "encoder2_PLACEHOLDER": (encoder_body, 2.0e-3, "placeholder", "2.0 g/cc guess"),
 "encoder2_shaft_PLACEHOLDER": (encoder_shaft, SS, "placeholder", "steel guess"),
 "motor_body_PLACEHOLDER":  (motor_body, 5.0e-3, "placeholder", "5.0 g/cc guess"),
 "motor_shaft_PLACEHOLDER": (motor_shaft, ST, "placeholder", "steel guess"),
 "controller_board_PLACEHOLDER": (pcb, 1.85e-3, "placeholder", "FR4, bare"),
 "board_standoff_M3x12": (pcb_standoff, AL, "purchased", "aluminum"),
 "screw_M4x12_flat":     (lambda: flat_screw(4, M4_CSK, 12), ST, "hardware", "steel"),
 "screw_M3x10_cap":      (lambda: cap_screw(3, 10), ST, "hardware", "steel"),
 "screw_M5x25_cap":      (lambda: cap_screw(5, 25), ST, "hardware", "steel"),
 "screw_M6x12_cap":      (lambda: cap_screw(6, 12), ST, "hardware", "steel"),
 "screw_M6x16_cap":      (lambda: cap_screw(6, 16), ST, "hardware", "steel"),
 "screw_M6x20_cap":      (lambda: cap_screw(6, 20), ST, "hardware", "steel"),
 "screw_M3x6_cap":       (lambda: cap_screw(3, 6), ST, "hardware", "steel"),
}
COL = {"machined":(0.75,0.77,0.80), "hardware":(0.25,0.25,0.27), "purchased":(0.55,0.57,0.60), "placeholder":(0.90,0.55,0.15)}
COLN = {"link":(0.20,0.45,0.85), "post":(0.45,0.47,0.50), "base_plate":(0.35,0.37,0.40), "controller_board_PLACEHOLDER":(0.1,0.5,0.25),
        "motor_body_PLACEHOLDER":(0.16,0.16,0.18), "elbow_shaft":(0.85,0.75,0.35)}

T = lambda x=0, y=0, z=0: L(V(x, y, z))
FLIP = L(V(0,0,0), V(1,0,0), 180)            # points a screw toward -z
def groups():
    """group -> [(part, location)] in local coordinates; link2 is given in link 1 z, origin at the elbow."""
    f, a, b = [], [], []
    zm = FP_Z+FP_T
    f += [("motor_plate", T(0,0,FP_Z)), ("motor_body_PLACEHOLDER", T(0,0,zm)), ("encoder1_PLACEHOLDER", T(0,0,zm+MOT_L))]
    f += [("screw_M6x20_cap", T(x,y,zm+MOT_FT)*FLIP) for x,y in square(MOT_SQ)]
    for x, y in square(2*ROD_XY):
        f += [("motor_rod", T(x,y,zm)), ("screw_M6x20_cap", T(x,y,FP_Z)), ("screw_M6x20_cap", T(x,y,Z_POST)*FLIP)]
    f += [("back_plate", T(0,0,Z_BP)), ("post", T(0,0,Z_PC)), ("base_plate", T())]
    f += [("screw_M6x16_cap", T(sx*22, y, Z_BP)) for sx in (1,-1) for y in PZ]
    for ang in SIDES:                        # brackets turned about the post axis (local y)
        R = T(0, AXIS_H, Z_PC)*L(V(0,0,0), V(0,1,0), -ang)*T(POST/2, 0, 0)
        f.append(("base_angle", R))
        for s in (22,-22):
            f.append(("screw_M6x12_cap", R*T(ANG_T,-30,s)*L(V(0,0,0), V(0,1,0), -90)))
            f.append(("screw_M6x12_cap", R*T(30,-ANG_T,s)*L(V(0,0,0), V(1,0,0), -90)))
    B = T(PCB_X, AXIS_H, PCB_Z)*L(V(0,0,0), V(1,0,0), 90)     # local +z -> up
    f.append(("controller_board_PLACEHOLDER", B*T(0,0,12)))
    for x, z in PCB_PTS:
        f += [("board_standoff_M3x12", B*T(x,-z,0)), ("screw_M3x6_cap", B*T(x,-z,13.6)*FLIP)]

    E = T(0,-L_CC,0)
    a += [("link", T()), ("shoulder_hub", T()), ("motor_shaft_PLACEHOLDER", T(0,0,zm)), ("elbow_housing", E),
          ("screw_M5x25_cap", T(16,9,20)*L(V(0,0,0), V(1,0,0), 90))]
    a += [("screw_M4x12_flat", T(x,y+o,-LINK_T)) for o in (0,-L_CC) for x,y in P4]
    a += [("bearing_688", E*T(0,0,-6)), ("bearing_688", E*T(0,0,HSG_L-BRG_W))]
    zp = FLG_T+STO_L; ze = zp+ENC_PLATE_T
    a += [("standoff_M3x50", E*T(x,y,FLG_T)) for x,y in polar(STO_R,4)]
    a += [("screw_M3x10_cap", E*T(x,y,ze)*FLIP) for x,y in polar(STO_R,4)]
    a += [("encoder2_plate", E*T(0,0,zp)), ("encoder2_PLACEHOLDER", E*T(0,0,ze))]
    a += [("screw_M3x10_cap", E*T(x,y,zp)) for x,y in polar(ENC_BC/2,3,90)]

    b += [("link", T(0,0,-LINK_T-GAP)), ("elbow_shaft", T()), ("shaft_shim", T(0,0,HSG_L)), ("shaft_collar_8mm", T(0,0,HSG_L+1)),
          ("coupling_PLACEHOLDER", T(0,0,SHAFT_END-CPL_L/2+1)), ("encoder2_shaft_PLACEHOLDER", T(0,0,ze-15))]
    b += [("screw_M4x12_flat", T(x,y,-2*LINK_T-GAP)) for x,y in P4]
    return {"stand_and_motor": f, "link1_group": a, "link2_group": b}

TURN = L(V(0,0,0), V(1,0,0), -90)            # local -> final frame

def main(out):
    os.makedirs(out+"/step/parts", exist_ok=True)
    solids = {n: p[0]().val() for n, p in PARTS.items()}
    for n, s in solids.items():
        assert s.isValid() and len(s.Solids()) == 1, (n, s.isValid(), len(s.Solids()))
        cq.exporters.export(cq.Workplane(obj=s), f"{out}/step/parts/{n}.step")
    G = groups(); subs = {}
    for g, items in G.items():
        asm, cnt = cq.Assembly(name=g), {}
        for n, loc in items:
            cnt[n] = cnt.get(n, 0)+1
            c = COLN.get(n, COL[PARTS[n][2]])
            total = sum(1 for m, _ in items if m == n)
            asm.add(solids[n], loc=loc, name=n if total == 1 else f"{n}_{cnt[n]}", color=cq.Color(*c))
        subs[g] = asm
    top = cq.Assembly(name="pendubot")
    top.add(subs["stand_and_motor"], loc=TURN); top.add(subs["link1_group"], loc=TURN)
    top.add(subs["link2_group"], loc=TURN*T(0,-L_CC,0))
    path = f"{out}/step/pendubot_assembly.step"
    top.export(path)
    # repeated parts share one definition; drop the instance number from its name
    txt = open(path).read()
    open(path, "w").write(re.sub(r"PRODUCT\('(\w+?)_1','\w+?_1'", r"PRODUCT('\1','\1'", txt))
    return solids, G

def props(items, solids, kinds=None):
    """mass kg, COM (local mm), inertia about the joint-axis direction through COM kg m^2"""
    m = 0; c = V(0,0,0); rows = []
    for n, loc in items:
        if n.startswith("motor_shaft") or (kinds and PARTS[n][2] not in kinds): continue
        s = solids[n].moved(loc); k = PARTS[n][1]*s.Volume()*1e-3
        cc = cq.Shape.centerOfMass(s); I = cq.Shape.matrixOfInertia(s)[2][2]*PARTS[n][1]*1e-9
        rows.append((k, cc, I)); m += k; c = c + cc*k
    c = c*(1/m)
    return m, c, sum(I + k*((cc.x-c.x)**2+(cc.y-c.y)**2)*1e-6 for k, cc, I in rows)

if __name__ == "__main__":
    out = os.path.dirname(os.path.abspath(__file__)) if len(sys.argv) < 2 else sys.argv[1]
    solids, G = main(out)
    with open(out+"/mass_properties.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["set","mass_kg","COM_from_joint_m","I_about_COM_kgm2"])
        for g in ("link1_group","link2_group"):
            for lab, k in (("all, with placeholder guesses", None), ("without placeholder parts", ("machined","hardware","purchased"))):
                m, c, I = props(G[g], solids, k)
                row = [f"{g}: {lab}", f"{m:.4f}", f"{-c.y/1000:.4f}", f"{I:.6f}"]; w.writerow(row); print(row, "x offset mm", round(c.x,3))
    with open(out+"/parts_list.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["part","quantity","kind","material_assumed","mass_each_g"])
        for n, p in PARTS.items():
            w.writerow([n, sum(1 for it in G.values() for m,_ in it if m==n), p[2], p[3], f"{solids[n].Volume()*p[1]:.1f}"])
