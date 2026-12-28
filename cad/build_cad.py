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
AXIS_H = 750.0                            # [ASSUMED] shoulder axis above base: 584.2 arm reach + 91.5 tallest item (emergency stop) + 74.3 to spare
BASE_X, BASE_Y, BASE_T = 480.0, 440.0, 0.5*IN  # [ASSUMED]
BASE_FRONT = -110.0
ANG, ANG_T, ANG_LEN = 2*IN, 0.25*IN, 70.0 # [ASSUMED] base angles
M6_CLR, M6_TAP = 6.6, 5.0                 # [STD]

# ---------------- clear box around the board ----------------
BOX_X, BOX_Y, BOX_T = (91.0, 199.0), (96.0, 204.0), 2.0   # [ASSUMED] outside, final frame; 2 mm clear acrylic
BOX_ROOM = 30.0                           # [ASSUMED] room above the board; C1 and C2 may be 27 mm tall
BOX_TABS = [(97.0, 90.0), (193.0, 90.0), (97.0, 210.0), (193.0, 210.0)]   # [ASSUMED] M3 screws into the base
# ---------------- items on the base, final-frame x and y (all [ASSUMED] positions) ----------------
BAT = (50.0, 145.0, 50.0)                 # [STD] example 6S 22.2 V 5000 mAh pack (Turnigy 20C listing, 765 g)
BAT_X, BAT_Y = -196.0, 184.5              # center of the battery
ACC_X, ACC_Y, ACC_T, ACC_P = 200.0, 100.0, 6.0, 25.0    # [ASSUMED] accessory plate with M4 holes every 25 mm
ACC_CY = -45.0
EST_S, EST_H, EST_TOP = 68.0, 53.0, 91.5  # [ASSUMED] emergency stop box; 91.5 mm is from the Schneider XALK178 sheet, read as the overall height
EST_X, EST_Y = -166.0, -51.0
RES_X, RES_Y = (160.0, 206.0), (257.0, 287.0)           # [ASSUMED] brake resistor, a generic 50 W aluminum-housed shape
FOOT_D, FOOT_H = 28.0, 15.0               # [ASSUMED] rubber feet
HOOD_F, HOOD_R = 60.0, 236.0              # [ASSUMED] cable end of the front and rear D-sub plugs
# ---------------- wires (for looks) ----------------
# Motor wire colors from Anaheim sheet L010350 for the example motor BLY343D-48V-1000. The sheet also lists a striped
# second lead for each phase, not drawn here. Contacts from pcb/PIN_MAP.md, positions from the KiCad file.
# Diameters and the routes are [ASSUMED]. name: (x of the contact, color)
PHASE_D, HALL_D = 2.5, 1.2
PHASES = {"wire_phase_C_black":(156.14, (0.05,0.05,0.05)), "wire_phase_B_red":(163.0, (0.85,0.08,0.08)), "wire_phase_A_yellow":(171.38, (0.98,0.82,0.05))}
HALLS  = {"wire_hall_ground_black":(161.82, (0.05,0.05,0.05)), "wire_hall_C_white":(164.59, (0.96,0.96,0.96)), "wire_hall_B_green":(167.36, (0.05,0.62,0.2)),
          "wire_hall_A_blue":(170.13, (0.1,0.3,0.9)), "wire_hall_supply_red":(172.9, (0.85,0.08,0.08))}
OTHERS = {"cable_encoder1":(0.42,0.44,0.47), "cable_emergency_stop":(0.42,0.44,0.47), "wire_battery_plus_red":(0.85,0.08,0.08), "wire_battery_minus_black":(0.05,0.05,0.05),
          "wire_brake_switched":(0.55,0.30,0.12), "wire_brake_supply":(0.85,0.08,0.08)}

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
# ---------------- controller board (the finished KiCad design) ----------------
PCB_FILE = "pendubot_controller"          # read from ../pcb/exports/: .step and _positions.csv
PCB_C = (150.0, -110.0)                   # board center in the KiCad file
PCB_T = 1.51                              # board thickness in the KiCad file
PCB_PTS = square(90)                      # 3 mm mounting holes, 90 mm square, from pcb/README.md
PCB_X, PCB_Z = 145.0, 150.0               # [ASSUMED] board center on the base: right of the post, behind the shoulder
PCB_LIFT = 12.0                           # [ASSUMED] standoff height
PCB_MIN_AREA = 9.0                        # components smaller than this seen from above (mm^2) are left out
TRAY_PTS = [(BAT_X+sx*18, BAT_Y+sy*(BAT[1]/2+10)) for sx in (1,-1) for sy in (1,-1)]
ACC_PTS = [(sx*(ACC_X/2-7), ACC_CY+sy*(ACC_Y/2-7)) for sx in (1,-1) for sy in (1,-1)]
def base():            # placed: top face at local y = AXIS_H
    b = W("XZ").box(BASE_X, BASE_Y, BASE_T, centered=(True, True, False)).edges("|Y").fillet(12)
    b = b.translate((0, AXIS_H+BASE_T, BASE_FRONT+BASE_Y/2)).faces("<Y").edges().chamfer(1.5)
    def yh(d, x, z): return cq.Workplane(obj=cq.Solid.makeCylinder(d/2, 60, V(x, AXIS_H-20, z), V(0,1,0)))
    for a in SIDES:
        c, s = round(math.cos(math.radians(a))), round(math.sin(math.radians(a)))
        for t in (22,-22):
            r = POST/2+30
            b = b.cut(yh(M6_TAP, r*c - t*s, Z_PC + r*s + t*c))
    for x, z in PCB_PTS: b = b.cut(yh(2.5, PCB_X+x, PCB_Z+z))
    for x, z in BOX_TABS: b = b.cut(yh(2.5, x, z))
    for x, z in TRAY_PTS+ACC_PTS: b = b.cut(yh(M4_TAP, x, z))
    return b
def load_board():
    """name -> shape for the bare board and its larger components, origin at the board center, underside at z = 0"""
    d = os.path.join(HERE, "..", "pcb", "exports", PCB_FILE)
    if not os.path.exists(d+".step"): sys.exit("Missing "+d+".step. Export it from KiCad or check out the branch that has pcb/.")
    ref = [(r["Ref"], float(r["PosX"]), float(r["PosY"])) for r in csv.DictReader(open(d+"_positions.csv")) if r["Side"] == "top"]
    j2, out, move = [], {}, L(V(-PCB_C[0], -PCB_C[1], 0))
    for s in cq.Compound.makeCompound(cq.importers.importStep(d+".step").vals()).Solids():
        q = s.BoundingBox()
        if q.xlen > 99 and q.ylen > 99: n = "controller_pcb"
        elif q.xmin > 135 and q.xmax < 189 and q.ymin > -76.5: j2.append(s); continue    # pieces of the stand-in motor D-sub
        elif q.xlen*q.ylen < PCB_MIN_AREA: continue
        else:                               # name it after the nearest part in the position list
            gap = lambda c: (max(q.xmin-c[1], 0, c[1]-q.xmax)+max(q.ymin-c[2], 0, c[2]-q.ymax), math.hypot(c[1]-q.center.x, c[2]-q.center.y))
            n = "board_"+min(ref, key=gap)[0]
            if n[6] == "U": s = box(q.xlen, q.ylen, q.zlen, q.zmin, q.center.x, q.center.y).val()   # chips as plain blocks, keeps the file small
        k, m = 2, n
        while m in out: m = f"{n}_{chr(95+k+1)}"; k += 1      # second solid of the same part gets _b, _c, ...
        out[m] = s.moved(move)
    out["board_J2"] = j2[0].fuse(*j2[1:]).moved(move)
    return out
def pcb_standoff(): return cyl(6, 12).union(cyl(3, 6, -6)).cut(cyl(2.5, 6, 6))

def fbox(x0, x1, y0, y1, z0, z1):      # box given in the final frame
    return W("XY").box(x1-x0, z1-z0, y1-y0, centered=False).translate((x0, -z1, y0))
def clear_box():
    zb = -AXIS_H; top = zb+PCB_LIFT+PCB_T+BOX_ROOM+BOX_T; t = BOX_T
    (x0, x1), (y0, y1) = BOX_X, BOX_Y
    b = fbox(x0, x1, y0, y1, zb, top)
    for x, y in BOX_TABS: b = b.union(fbox(x-5, x+5, min(y-6, y0), y0+t, zb, zb+t) if y < y0 else fbox(x-5, x+5, y1-t, y+6, zb, zb+t))
    b = b.cut(fbox(x0+t, x1-t, y0+t, y1-t, zb-1, top-t))
    for x, y in BOX_TABS: b = b.cut(cq.Workplane(obj=cq.Solid.makeCylinder(1.7, 20, V(x, -zb-10, y), V(0,1,0))))
    def bb(n):                             # connector extents in the final frame
        q = BOARD[n].BoundingBox(); z = zb+PCB_LIFT
        return q.xmin+PCB_X, q.xmax+PCB_X, q.zmin+z, q.zmax+z, (q.ymin+q.ymax)/2+PCB_Z
    m = 1.5
    for n in ("board_J3", "board_J4"): a = bb(n); b = b.cut(fbox(a[0]-m, a[1]+m, y0-1, y0+t+1, a[2]-m, a[3]+m))
    for n in ("board_J1", "board_J2"): a = bb(n); b = b.cut(fbox(a[0]-m, a[1]+m, y1-t-1, y1+1, a[2]-m, a[3]+m))
    a = bb("board_J7"); ym = PCB_Z-PCB_C[1]-126.05; zm = (a[2]+a[3])/2
    return b.cut(fbox(x1-t-1, x1+1, ym-7.5, ym+7.5, zm-4.5, zm+4.5))      # USB-C, room for the plug body

def tube(pts, d, rad):
    """round wire through points given in the final frame, corners rounded with radius rad"""
    P = [V(x, -z, y) for x, y, z in pts]; edges, a = [], P[0]
    for i in range(1, len(P)-1):
        u, v = (P[i]-P[i-1]).normalized(), (P[i+1]-P[i]).normalized()      # all corners are 90 degrees
        s0, s1 = P[i]-u*rad, P[i]+v*rad
        mid = P[i]+(v-u)*rad+(u-v)*(rad*math.sqrt(0.5))
        edges += [cq.Edge.makeLine(a, s0), cq.Edge.makeThreePointArc(s0, mid, s1)]; a = s1
    edges.append(cq.Edge.makeLine(a, P[-1]))
    d0 = (P[1]-P[0]).normalized()
    prof = W(cq.Plane(P[0], normal=d0)).circle(d/2)
    return prof.sweep(W("XY").newObject([cq.Wire.assembleEdges(edges)]), transition="right")
def fcyl(d, x, y, z0, z1): return cq.Workplane(obj=cq.Solid.makeCylinder(d/2, z1-z0, V(x, -z1, y), V(0,1,0)))    # vertical, final frame
ZB = -AXIS_H                               # top of the base in the final frame
X_UP = POST/2+1.5+2.2                      # wires run up the right side of the post here, inside the cable tray
def conn(n):                               # connector on the board: x range, z range in the final frame
    q = BOARD[n].BoundingBox(); return q.xmin+PCB_X, q.xmax+PCB_X, q.zmin+ZB+PCB_LIFT, q.zmax+ZB+PCB_LIFT
def route():
    zb = ZB+PCB_LIFT; zu = ZB+60; lead_y = FP_Z+FP_T+60+14; out = {}   # lead_y: rear of the motor's lead block
    for k, (n, (x, _)) in enumerate(PHASES.items()):
        y, zt, yb, tx = 244+3.5*k, 81+3.5*k, 140+4*k, -10+3.5*k
        out[n] = tube([(x, HOOD_R, zb+8.1), (x, y, zb+8.1), (x, y, zu), (X_UP, y, zu), (X_UP, y, zt), (X_UP, yb, zt), (tx, yb, zt), (tx, yb, 48), (tx, lead_y, 48)], PHASE_D, 6)
    for k, (n, (x, _)) in enumerate(HALLS.items()):
        f, xs, y, zt, yb, tx = 48-2*k, 86-2.5*k, 227+2*k, 68+2*k, 153+2.5*k, 2+2.2*k
        z, zf, zh = zb+8.96, ZB+1, ZB+68+2*k
        out[n] = tube([(x, HOOD_F, z), (x, f, z), (x, f, zf), (xs, f, zf), (xs, 165, zf), (xs, 165, zh), (xs, y, zh), (X_UP, y, zh), (X_UP, y, zt), (X_UP, yb, zt), (tx, yb, zt), (tx, yb, 48), (tx, lead_y, 48)], HALL_D, 4)
    c = conn("board_J3"); x = (c[0]+c[1])/2; z = zb+8.96
    out["cable_encoder1"] = tube([(x, HOOD_F, z), (x, 28, z), (x, 28, ZB+2.5), (70, 28, ZB+2.5), (70, 165, ZB+2.5), (70, 165, ZB+84), (70, 219, ZB+84), (X_UP, 219, ZB+84), (X_UP, 219, -32), (70, 219, -32), (70, 151, -32), (0, 151, -32), (0, 151, -24)], 4, 5)
    out["cable_emergency_stop"] = tube([(175.7, HOOD_F, z), (175.7, 16, z), (175.7, 16, ZB+3), (EST_X, 16, ZB+3), (EST_X, EST_Y+EST_S/2, ZB+3)], 4, 6)
    zl, zw, zj, ye = ZB+40, ZB+9.5, ZB+18, BAT_Y+BAT[1]/2
    for n, x0, y, x in (("wire_battery_plus_red", BAT_X-4, 282, 122.5), ("wire_battery_minus_black", BAT_X+4, 276, 117.42)):   # J1 pin 1 is +
        out[n] = tube([(x0, ye, zl), (x0, y, zl), (x0, y, zw), (x, y, zw), (x, 212, zw), (x, 212, zj), (x, 198.6, zj)], 4, 4)
    for n, x, y in (("wire_brake_switched", 142.42, 276), ("wire_brake_supply", 149.28, 268)):      # J2 contacts A1 and A2
        out[n] = tube([(x, HOOD_R, zb+8.1), (x, y, zb+8.1), (RES_X[0], y, zb+8.1)], PHASE_D, 5)
    return out
def hood(n, y0, y1, sgn):                  # simple D-sub plug housing with two thumb screws
    x0, x1, _, _ = conn(n); z = ZB+PCB_LIFT+8.6; o = y0 if sgn < 0 else y1
    b = fbox(x0, x1, y0, y1, z-8, z+8).edges("|Z").fillet(4)
    for x in (x0+2.8, x1-2.8): b = b.union(cyl(4, 8, o if sgn > 0 else o-8, x, -z))
    return b
def battery(): return fbox(BAT_X-BAT[0]/2, BAT_X+BAT[0]/2, BAT_Y-BAT[1]/2, BAT_Y+BAT[1]/2, ZB+3, ZB+3+BAT[2]).edges("|Z").fillet(5)
def battery_tray():
    w, l = BAT[0]/2+5, BAT[1]/2+4
    b = fbox(BAT_X-w, BAT_X+w, BAT_Y-l, BAT_Y+l, ZB, ZB+21).edges("|Y").fillet(3)
    b = b.cut(fbox(BAT_X-w+3, BAT_X+w-3, BAT_Y-l+3, BAT_Y+l-3, ZB+3, ZB+30))
    for x, y in TRAY_PTS:
        y0, y1 = sorted((y+(5 if y > BAT_Y else -5), BAT_Y+(l if y > BAT_Y else -l)-(1 if y > BAT_Y else -1)))
        b = b.union(fbox(x-6, x+6, y0, y1, ZB, ZB+3)).cut(fcyl(M4_CLR, x, y, ZB-1, ZB+4))
    return b
STRAP_Y = [BAT_Y-38, BAT_Y+38]
def battery_strap():                       # placed at BAT_Y
    w, z = BAT[0]/2, ZB+3
    return fbox(BAT_X-w-1.5, BAT_X+w+1.5, BAT_Y-10, BAT_Y+10, z, z+BAT[2]+1.5).cut(fbox(BAT_X-w, BAT_X+w, BAT_Y-20, BAT_Y+20, z-1, z+BAT[2]))
def battery_plug():
    b = fbox(-140, -110, 270, 288, ZB+3, ZB+16).edges("|X").fillet(2)
    for y in (276, 282): b = b.cut(cq.Workplane(obj=cq.Solid.makeCylinder(2, 60, V(-160, -ZB-9.5, y), V(1,0,0))))
    return b
def accessory_plate():
    b = fbox(-ACC_X/2, ACC_X/2, ACC_CY-ACC_Y/2, ACC_CY+ACC_Y/2, ZB, ZB+ACC_T).edges("|Y").fillet(5).faces("<Y").edges().chamfer(0.8)
    for x, y in ACC_PTS: b = b.cut(fcyl(M4_CLR, x, y, ZB-1, ZB+20))
    for i in range(8):
        for j in range(4): b = b.cut(fcyl(M4_TAP, (i-3.5)*ACC_P, ACC_CY+(j-1.5)*ACC_P, ZB-1, ZB+20))
    return b
def estop_box(): return fbox(EST_X-EST_S/2, EST_X+EST_S/2, EST_Y-EST_S/2, EST_Y+EST_S/2, ZB, ZB+EST_H).edges("|Y").fillet(6).faces("<Y").edges().fillet(2)
def estop_button(): return fcyl(24, EST_X, EST_Y, ZB+EST_H, ZB+EST_TOP-20).union(fcyl(40, EST_X, EST_Y, ZB+EST_TOP-22, ZB+EST_TOP).faces("<Y").edges().fillet(8))
def heat_sink():
    (x0, x1), (y0, y1) = RES_X, RES_Y
    b = fbox(x0-2, x1+4, y0-1, y1+3, ZB, ZB+12)
    for i in range(6): b = b.cut(fbox(x0-9, x1+9, y0+2+5*i, y0+4.5+5*i, ZB-1, ZB+8))
    return b
def brake_resistor():
    (x0, x1), (y0, y1) = RES_X, RES_Y
    b = fbox(x0, x1, y0, y1, ZB+12, ZB+15).union(fbox(x0, x1, y0+5, y1-5, ZB+12, ZB+28).edges("|X and <Y").fillet(4))
    for i in range(5): b = b.cut(fbox(x0-1, x1+1, y0+7+3.4*i, y0+8.4+3.4*i, ZB+25.5, ZB+40))
    return b.union(fbox(x0, x0+3, y0+8, y1-8, ZB+14, ZB+24))
def rubber_foot(): return cyl(FOOT_D, FOOT_H).faces(">Z").edges().chamfer(3)
FEET = [(sx*(BASE_X/2-28), y) for sx in (1,-1) for y in (BASE_FRONT+28, BASE_FRONT+BASE_Y-28)]
def pendubot_text():                       # raised letters joined by the line under them, so it is one part
    pl = cq.Plane(origin=(BASE_X/2-18, AXIS_H, BASE_FRONT+16), xDir=(1,0,0), normal=(0,-1,0))
    t = W(pl).text("Pendubot", 22, 0.8, combine=False, halign="right", valign="bottom", kind="bold"); q = t.combine().val().BoundingBox()
    zlow = min(s.BoundingBox().zmin for s in t.solids().vals())
    return t.combine().union(fbox(q.xmin, q.xmax, zlow-1.4, max(s.BoundingBox().zmin for s in t.solids().vals())+0.6, ZB, ZB+0.8))
def post_cap(): return W("XZ").box(POST, POST, 4, centered=(True,True,False)).edges("|Y").fillet(3).faces("<Y").edges().chamfer(1).union(W("XZ").workplane(offset=-8).box(POST-2*POST_T-0.4, POST-2*POST_T-0.4, 8, centered=(True,True,False)))
def gusset():                              # sits in the middle of a base angle, same frame
    t, a = ANG_T, ANG-2
    return W("XY").polyline([(t,-t),(a,-t),(a,-t-3),(t+3,-a),(t,-a)]).close().extrude(6).translate((0,0,-3))
def cable_tray():                          # U channel on the right face of the post, held shut by cross bars
    x, z0, z1 = POST/2, ZB+98, 45.0
    b = fbox(x, x+12, 212, 258, z0, z1).cut(fbox(x+1.5, x+20, 214, 256, z0-1, z1+1))
    for i in range(5): z = z0+12+i*(z1-z0-24-75)/4; b = b.union(fbox(x+8, x+12, 212, 258, z-6, z+6))
    return b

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
 "board_standoff_M3x12": (pcb_standoff, AL, "purchased", "aluminum"),
 "electronics_box":      (clear_box, 1.18e-3, "cover", "clear acrylic"),
 "battery_pack":         (battery, 765/(50*145*50), "purchased", "6S lithium pack, 765 g listed"),
 "battery_tray":         (battery_tray, None, "accessory", "plastic"),
 "battery_strap":        (battery_strap, None, "accessory", "webbing"),
 "battery_plug":         (battery_plug, None, "accessory", "plastic"),
 "accessory_plate":      (accessory_plate, AL, "machined", "6061-T6"),
 "emergency_stop_box":   (estop_box, None, "accessory", "plastic"),
 "emergency_stop_button": (estop_button, None, "accessory", "plastic"),
 "heat_sink":            (heat_sink, AL, "purchased", "aluminum"),
 "brake_resistor":       (brake_resistor, None, "purchased", "aluminum housing"),
 "rubber_foot":          (rubber_foot, None, "accessory", "rubber"),
 "pendubot_text":        (pendubot_text, None, "accessory", "for looks"),
 "post_cap":             (post_cap, None, "accessory", "plastic"),
 "gusset":               (gusset, AL, "machined", "6061-T6"),
 "cable_tray":           (cable_tray, None, "accessory", "plastic"),
 "plug_motor":           (lambda: hood("board_J2", 206.7, HOOD_R, 1), None, "accessory", "plastic"),
 "plug_encoders":        (lambda: hood("board_J3", HOOD_F, 93.6, -1), None, "accessory", "plastic"),
 "plug_hall_and_stop":   (lambda: hood("board_J4", HOOD_F, 93.6, -1), None, "accessory", "plastic"),
 "screw_M4x8_cap":       (lambda: cap_screw(4, 8), ST, "hardware", "steel"),
 "screw_M4x12_flat":     (lambda: flat_screw(4, M4_CSK, 12), ST, "hardware", "steel"),
 "screw_M3x10_cap":      (lambda: cap_screw(3, 10), ST, "hardware", "steel"),
 "screw_M5x25_cap":      (lambda: cap_screw(5, 25), ST, "hardware", "steel"),
 "screw_M6x12_cap":      (lambda: cap_screw(6, 12), ST, "hardware", "steel"),
 "screw_M6x16_cap":      (lambda: cap_screw(6, 16), ST, "hardware", "steel"),
 "screw_M6x20_cap":      (lambda: cap_screw(6, 20), ST, "hardware", "steel"),
 "screw_M3x6_cap":       (lambda: cap_screw(3, 6), ST, "hardware", "steel"),
}
COL = {"machined":(0.75,0.77,0.80), "hardware":(0.25,0.25,0.27), "purchased":(0.55,0.57,0.60), "placeholder":(0.90,0.55,0.15), "board":(0.13,0.13,0.14), "cover":(0.80,0.92,1.0,0.15), "wire":(0.12,0.12,0.13), "accessory":(0.16,0.16,0.18)}
COLN = {"link":(0.20,0.45,0.85), "post":(0.45,0.47,0.50), "base_plate":(0.20,0.21,0.23), "controller_pcb":(0.1,0.42,0.22),
        "motor_body_PLACEHOLDER":(0.16,0.16,0.18), "elbow_shaft":(0.85,0.75,0.35),
        "battery_pack":(0.12,0.22,0.50), "battery_strap":(0.95,0.50,0.10), "battery_plug":(0.98,0.80,0.10), "emergency_stop_box":(0.98,0.80,0.10), "emergency_stop_button":(0.82,0.06,0.06),
        "brake_resistor":(0.80,0.65,0.30), "pendubot_text":(0.95,0.95,0.95), "accessory_plate":(0.62,0.65,0.69), "heat_sink":(0.45,0.47,0.50)}

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = load_board()
for _n, _s in BOARD.items():
    PARTS[_n] = (lambda _s=_s: W("XY").newObject([_s]), 1.85e-3 if _n == "controller_pcb" else None, "board", "FR4, bare" if _n == "controller_pcb" else "")
    if _n != "controller_pcb":
        COLN[_n] = {"board_J1":(0.25,0.6,0.35), "board_C1":(0.1,0.3,0.7), "board_C2":(0.1,0.3,0.7)}.get(_n, (0.7,0.7,0.68) if _n[6] in "JYS" else (0.13,0.13,0.14))

for _n, _s in route().items():
    PARTS[_n] = (lambda _s=_s: _s, None, "wire", "for looks"); COLN[_n] = OTHERS.get(_n) or {**PHASES, **HALLS}[_n][1]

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
        if ang != 90: f.append(("gusset", R))        # not at the rear, where the battery wires pass
        for s in (22,-22):
            f.append(("screw_M6x12_cap", R*T(ANG_T,-30,s)*L(V(0,0,0), V(0,1,0), -90)))
            f.append(("screw_M6x12_cap", R*T(30,-ANG_T,s)*L(V(0,0,0), V(1,0,0), -90)))
    B = T(PCB_X, AXIS_H, PCB_Z)*L(V(0,0,0), V(1,0,0), 90)     # local +z -> up
    f += [(n, B*T(0,0,PCB_LIFT)) for n in BOARD]
    for x, z in PCB_PTS:
        f += [("board_standoff_M3x12", B*T(x,-z,0)), ("screw_M3x6_cap", B*T(x,-z,PCB_LIFT+PCB_T)*FLIP)]

    f.append(("electronics_box", T()))
    f += [("screw_M3x6_cap", T(x, AXIS_H-BOX_T, z)*L(V(0,0,0), V(1,0,0), -90)) for x, z in BOX_TABS]
    f += [(n, T()) for n in [*PHASES, *HALLS, *OTHERS]]
    f += [(n, T()) for n in ("battery_pack", "battery_tray", "battery_plug", "accessory_plate", "emergency_stop_box", "emergency_stop_button", "heat_sink", "brake_resistor",
                             "pendubot_text", "cable_tray", "plug_motor", "plug_encoders", "plug_hall_and_stop")]
    f += [("battery_strap", T(0,0,y-BAT_Y)) for y in STRAP_Y] + [("post_cap", T(0,-FP_S/2,Z_PC))]
    f += [("rubber_foot", T(x, AXIS_H+BASE_T, y)*L(V(0,0,0), V(1,0,0), -90)) for x, y in FEET]
    f += [("screw_M4x8_cap", T(x, AXIS_H-t, y)*L(V(0,0,0), V(1,0,0), -90)) for pts, t in ((TRAY_PTS, 3), (ACC_PTS, ACC_T)) for x, y in pts]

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
        if n not in BOARD: cq.exporters.export(cq.Workplane(obj=s), f"{out}/step/parts/{n}.step")
    color = lambda n: cq.Color(*COLN.get(n, COL[PARTS[n][2]]))
    b = cq.Assembly(name="controller_board")
    for n in BOARD: b.add(solids[n], name=n, color=color(n))
    b.export(f"{out}/step/parts/controller_board.step", write_pcurves=False)
    G = groups(); subs = {}
    for g, items in G.items():
        asm, cnt = cq.Assembly(name=g), {}
        for n, loc in items:
            cnt[n] = cnt.get(n, 0)+1
            total = sum(1 for m, _ in items if m == n)
            asm.add(solids[n], loc=loc, name=n if total == 1 else f"{n}_{cnt[n]}", color=color(n))
        subs[g] = asm
    top = cq.Assembly(name="pendubot")
    top.add(subs["stand_and_motor"], loc=TURN); top.add(subs["link1_group"], loc=TURN)
    top.add(subs["link2_group"], loc=TURN*T(0,-L_CC,0))
    path = f"{out}/step/pendubot_assembly.step"
    top.export(path, write_pcurves=False)       # smaller file, same shapes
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
            w.writerow([n, sum(1 for it in G.values() for m,_ in it if m==n), p[2], p[3], f"{solids[n].Volume()*p[1]:.1f}" if p[1] else "not estimated"])
