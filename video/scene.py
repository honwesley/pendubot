"""Pendubot launch video in Blender 5.3. Builds each shot from the CAD parts and the simulation motions.

    blender -b --factory-startup --python-exit-code 1 --python video/scene.py -- [options]

    --list                 print the shots and their frames
    --frames 121,400-420   frames to render, 1 to 1800, 30 a second (default: all). Finished files are skipped
    --shot 5a              render a whole shot instead
    --layer picture|words  the 3D picture (default), or the words on a transparent background
    --out DIR              where the PNG files go (default: video/render/picture or video/render/words)
    --engine cycles|eevee  default cycles          --samples N     default 96 for cycles, 32 for eevee
    --scale 50             percent of 1080 x 1350  --cpu           do not use the graphics card
    --motion DIR           default: video/motion if it has the file, otherwise video/motion_sample
    --save FILE.blend      also save the scene of the last shot that was built, to look at in Blender

Motion files: CSV with t in seconds, then <arm>_q1,<arm>_q2 in radians. q1 is link 1 from vertically UP,
q2 is link 2 RELATIVE to link 1, positive turns toward +X (to the right seen from the front).
Lengths: 1 Blender unit = 100 mm. Origin at the shoulder, +X right, +Z up, the arm is on the -Y side.
"""
import argparse, bisect, csv, json, math, os, random, shutil, sys
import bpy, numpy as np
from bpy_extras import anim_utils
from mathutils import Vector as V, Quaternion

HERE = os.path.dirname(os.path.abspath(__file__)); FPS, L = 30, 2.794
argv = sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else []
ap = argparse.ArgumentParser(prog="scene.py")
for a, k in (("--frames", {}), ("--shot", {}), ("--layer", dict(default="picture", choices=["picture", "words"])), ("--out", {}),
             ("--engine", dict(default="cycles", choices=["cycles", "eevee"])), ("--samples", dict(type=int)), ("--scale", dict(type=int, default=100)),
             ("--motion", {}), ("--save", {}), ("--list", dict(action="store_true")), ("--cpu", dict(action="store_true"))): ap.add_argument(a, **k)
A = ap.parse_args(argv)

BLUE, ORANGE, VIOLET, WHITE = (.02, .14, .80), (.95, .20, .01), (.45, .10, .95), (1, 1, 1)
clamp = lambda x: min(1.0, max(0.0, x))
def ease(t, a, b): u = clamp((t-a)/(b-a)); return u*u*(3-2*u)
def lerp(a, b, u): return a+(b-a)*u

# ------------------------------------------------------------------ geometry
Z = np.load(os.path.join(HERE, "parts.npz")); META = json.loads(str(Z["meta"]))
def part(k): return Z[f"v{k}"]/200.0, Z[f"t{k}"], Z[f"p{k}"], Z[f"c{k}"]          # mm

def principled(name, color, metal=0.0, rough=.4, emit=None, strength=0.0, alpha=1.0, coat=0.0):
    m = bpy.data.materials.get(name)
    if m: return m
    m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"].inputs
    b["Base Color"].default_value = (*color, 1); b["Metallic"].default_value = metal; b["Roughness"].default_value = rough
    b["Alpha"].default_value = alpha; b["Coat Weight"].default_value = coat
    if emit: b["Emission Color"].default_value = (*emit, 1); b["Emission Strength"].default_value = strength
    return m
def material(name, group, c):
    if name == "link": return principled(group+"_anodized", BLUE if group == "link1" else ORANGE, .9, .26)
    if name == "board_PCB": return board_material()
    if name == "electronics_box": return principled("acrylic", (.8, .92, 1), 0, .04, alpha=.07)
    if name == "elbow_shaft": return principled("gold", (.95, .58, .18), 1, .2)
    if "screw" in name or "shim" in name: return principled("black_steel", (.05, .05, .055), .9, .32)
    c = tuple(float(x) for x in c); grey = max(c)-min(c) < .1
    if group == "board" and max(c) > .4 and min(c) > .3: return principled("tinned", (.75, .74, .70), 1, .28)
    if grey and .2 < max(c) < .75 and "rubber" not in name: return principled("aluminum_%.2f" % c[0], c, 1, .3)
    return principled("plain_%.2f_%.2f_%.2f" % c, c, 0, .38, coat=.2)

def board_material():
    m = bpy.data.materials.get("board")
    if m: return m
    m = bpy.data.materials.new("board"); m.use_nodes = True; t = m.node_tree; n, link = t.nodes, t.links.new; b = n["Principled BSDF"].inputs
    pos = n.new("ShaderNodeNewGeometry"); sep = n.new("ShaderNodeSeparateXYZ"); obj = n.new("ShaderNodeTexCoord"); link(obj.outputs["Object"], sep.inputs[0])
    def math_(op, x, y):
        k = n.new("ShaderNodeMath"); k.operation = op
        for i, v in enumerate((x, y)):
            if isinstance(v, (int, float)): k.inputs[i].default_value = v
            else: link(v, k.inputs[i])
        return k.outputs[0]
    uv = n.new("ShaderNodeCombineXYZ"); link(math_("SUBTRACT", sep.outputs[0], .95), uv.inputs[0]); link(math_("SUBTRACT", sep.outputs[1], 1.0), uv.inputs[1])
    im = n.new("ShaderNodeTexImage"); im.image = bpy.data.images.load(os.path.join(HERE, "board_top.png")); im.image.colorspace_settings.name = "Non-Color"; im.interpolation = "Cubic"
    link(uv.outputs[0], im.inputs[0]); rgb = n.new("ShaderNodeSeparateColor"); link(im.outputs[0], rgb.inputs[0])
    nrm = n.new("ShaderNodeSeparateXYZ"); link(pos.outputs["Normal"], nrm.inputs[0]); top = math_("GREATER_THAN", nrm.outputs[2], .5)
    cu, pad, silk = (math_("MULTIPLY", rgb.outputs[i], top) for i in range(3))
    def mix(f, a, c):
        k = n.new("ShaderNodeMix"); k.data_type = "RGBA"; link(f, k.inputs[0])
        for s, v in ((6, a), (7, c)):
            if isinstance(v, tuple): k.inputs[s].default_value = (*v, 1)
            else: link(v, k.inputs[s])
        return k.outputs[2]
    link(mix(silk, mix(pad, mix(cu, (.004, .018, .012), (.010, .060, .036)), (.90, .60, .24)), (.85, .85, .85)), b["Base Color"])
    link(pad, b["Metallic"]); b["Roughness"].default_value = .3; b["Coat Weight"].default_value = .4
    # light running along the traces
    wave = n.new("ShaderNodeTexWave"); wave.name = "pulse"; wave.wave_type = "BANDS"; wave.bands_direction = "DIAGONAL"
    wave.inputs["Scale"].default_value = 1.1; wave.inputs["Distortion"].default_value = 3; link(uv.outputs[0], wave.inputs[0])
    glow = math_("MULTIPLY", math_("MULTIPLY", math_("POWER", wave.outputs[1], 6), cu), math_("SUBTRACT", 1, pad)); g = math_("MULTIPLY", glow, 0.0); g.node.name = "glow"
    b["Emission Color"].default_value = (.05, .75, .45, 1); link(g, b["Emission Strength"])
    return m

def mesh(key, sel, lift=None):
    """One mesh of all parts that sel(name, group) accepts. Cached, so many arms share it."""
    me = bpy.data.meshes.get(key)
    if me: return me
    Vs, Ts, Ms, mats, n = [], [], [], [], 0
    for k, (name, group) in enumerate(META):
        if not sel(name, group): continue
        v, t, pal, ci = part(k); ids = []
        for c in pal:
            m = material(name, group, c)
            if m not in mats: mats.append(m)
            ids.append(mats.index(m))
        Vs.append(v); Ts.append(t+n); Ms.append(np.array(ids)[ci]); n += len(v)
    return new_mesh(key, np.vstack(Vs)/100-np.array(lift or (0, 0, 0)), np.vstack(Ts), mats, np.concatenate(Ms))
def new_mesh(key, v, t, mats, mi=None):
    me = bpy.data.meshes.new(key); me.from_pydata([], [], [])
    me.vertices.add(len(v)); me.vertices.foreach_set("co", v.astype(np.float32).ravel()); me.loops.add(3*len(t)); me.loops.foreach_set("vertex_index", t.astype(np.int32).ravel())
    me.polygons.add(len(t)); me.polygons.foreach_set("loop_start", np.arange(0, 3*len(t), 3, dtype=np.int32))
    for m in mats: me.materials.append(m)
    if mi is not None: me.polygons.foreach_set("material_index", mi.astype(np.int32))
    me.update(calc_edges=True); me.validate(); me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), bool)); me.set_sharp_from_angle(angle=math.radians(28)); return me

FINE = ("screw", "wire", "cable_e", "standoff_M3", "gusset", "text", "strap", "plug", "bearing", "board_", "tray", "shim", "foot")
HEAD = ("motor_", "encoder1", "screw_M6x20", "shoulder")
def add(obj, parent=None, loc=(0, 0, 0)):
    bpy.context.scene.collection.objects.link(obj); obj.location = loc; obj.parent = parent; return obj
class Arm:
    """stand: 'full', 'lite' (few parts, for the crowd), 'head' (only the motor, floating) or None"""
    def __init__(s, loc=(0, 0, 0), stand="full", link2=True):
        lite = stand == "lite"; tag = "lite" if lite else "full"; ok = lambda n: not (lite and any(f in n for f in FINE))
        s.root = add(bpy.data.objects.new("arm", None), None, loc)
        if stand == "head": add(bpy.data.objects.new("head", mesh("head", lambda n, g: g == "stand" and n.startswith(HEAD))), s.root)
        elif stand: add(bpy.data.objects.new("stand", mesh("stand_"+tag, lambda n, g: (g == "stand" or g == "board" and not lite) and ok(n))), s.root)
        s.j1 = add(bpy.data.objects.new("link1", mesh("link1_"+tag, lambda n, g: g == "link1" and ok(n))), s.root)
        s.j2 = add(bpy.data.objects.new("link2", mesh("link2_"+tag, lambda n, g: g == "link2" and ok(n), (0, 0, L))), s.j1, (0, 0, L)) if link2 else None
    def pose(s, q1, q2):
        s.j1.rotation_euler.y = q1; s.j2.rotation_euler.y = q2; return s
    def play(s, file, arm, sim):
        """sim(t): simulation time to show at t seconds into the shot"""
        t, q = motion(file)[0], motion(file)[1][arm]
        for o, y in ((s.j1, q[0]), (s.j2, q[1])): key(o, "rotation_euler", 1, lambda u, y=y: float(np.interp(sim(u), t, y)), sub=3)
        return s
_m = {}
def motion(file):
    if file not in _m:
        for d in ([A.motion] if A.motion else [])+[os.path.join(HERE, "motion"), os.path.join(HERE, "motion_sample")]:
            f = os.path.join(d, file)
            if os.path.exists(f): break
        else: raise SystemExit("Missing motion file "+file)
        print("motion:", f); head = open(f).readline().strip().split(","); M = np.loadtxt(f, delimiter=",", skiprows=1).T
        _m[file] = M[0], {head[i][:-3]: (M[i], M[i+1]) for i in range(1, len(head), 2)}
    return _m[file]

# ------------------------------------------------------------------ animation helpers. t = seconds into the shot
T0 = T1 = 0.0
def frames(sub=1): a, b = round(T0*FPS)+1, round(T1*FPS)+1; return [a+i/sub for i in range(-sub, (b-a+1)*sub+1)]
def key(owner, path, idx, fn, sub=1):
    fr = frames(sub); ys = [fn((f-1)/FPS-T0) for f in fr]; k = dict(index=idx) if idx is not None else {}
    owner.keyframe_insert(path, frame=fr[0], **k); ad = owner.id_data.animation_data
    if not isinstance(owner, bpy.types.ID): path = owner.path_from_id(path)
    fc = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot).fcurves.find(path, index=idx or 0)
    fc.keyframe_points.add(len(fr)-1); fc.keyframe_points.foreach_set("co", np.array([fr, ys], np.float32).T.ravel())
    for p in fc.keyframe_points: p.interpolation = "LINEAR"
    fc.update()
def camera(fn, fstop=None):
    """fn(t) -> position, target, height of the picture [units] at the target"""
    d = bpy.data.cameras.new("cam"); o = add(bpy.data.objects.new("cam", d)); bpy.context.scene.camera = o
    d.sensor_fit = "VERTICAL"; d.sensor_height = 36; d.clip_start = .01; d.clip_end = 2000; o.rotation_mode = "QUATERNION"; prev = [None]
    def quat(t):
        p, q, _ = fn(t); r = (V(q)-V(p)).to_track_quat("-Z", "Y")
        if prev[0] and prev[0].dot(r) < 0: r.negate()
        prev[0] = r; return r
    for i in range(3): key(o, "location", i, lambda t, i=i: fn(t)[0][i])
    for i in range(4): prev[0] = None; key(o, "rotation_quaternion", i, lambda t, i=i: quat(t)[i])
    key(d, "lens", None, lambda t: 18*(V(fn(t)[1])-V(fn(t)[0])).length/(fn(t)[2]/2))
    if fstop: d.dof.use_dof = True; d.dof.aperture_fstop = fstop; key(d, "dof.focus_distance", None, lambda t: (V(fn(t)[1])-V(fn(t)[0])).length)
    return o
def orbit(target, az, el, h, lens=70):
    """camera position az degrees right of the front and el degrees up, so the picture is h units tall at the target"""
    d = h/2*lens/18; a, e = math.radians(az), math.radians(el); return V(target)+d*V((math.sin(a)*math.cos(e), -math.cos(a)*math.cos(e), math.sin(e)))
def light(loc, target, size, watts, color=WHITE, sizey=None, spread=math.pi):
    d = bpy.data.lights.new("area", "AREA"); d.shape = "RECTANGLE"; d.size = size; d.size_y = sizey or size; d.energy = watts; d.color = color; d.spread = spread
    o = add(bpy.data.objects.new("light", d), None, loc); o.rotation_euler = (V(target)-V(loc)).to_track_quat("-Z", "Y").to_euler(); return o
def world(color, strength=1):
    w = bpy.data.worlds.new("w"); w.use_nodes = True; bpy.context.scene.world = w; b = w.node_tree.nodes["Background"].inputs; b[0].default_value = (*color, 1); b[1].default_value = strength
def floor(color=(.010, .010, .012), rough=.48, z=-7.78, size=900):
    s = size; add(bpy.data.objects.new("floor", new_mesh("floor", np.array([[-s, -s, z], [s, -s, z], [s, s, z], [-s, s, z]], float), np.array([[0, 1, 2], [0, 2, 3]]), [principled("floor", color, 0, rough)])))
def studio(c=(0, 0, 0), k=1.0, floor_=True):
    """black room: two strip lights behind for the edges, one soft light in front"""
    world((.004, .005, .008)); c = V(c)
    if floor_: floor()
    light(c+V((-13, 9, 9)), c, 2.5, 9000*k, (.75, .86, 1), 18); light(c+V((13, 10, 9)), c, 2.5, 9000*k, (1, .90, .78), 18)
    light(c+V((-9, -15, 11)), c, 9, 4800*k); light(c+V((13, -9, 5)), c, 3, 2000*k, (.8, .9, 1), 14); light(c+V((0, 2, 17)), c, 7, 2500*k)
def text3d(s, loc, size, strength=1.0, color=WHITE, align="CENTER", rot=(math.pi/2, 0, 0)):
    c = bpy.data.curves.new("text", "FONT"); c.body = s; c.size = size; c.align_x = align; c.align_y = "CENTER"; c.font = font("Bold"); c.space_character = .97
    m = bpy.data.materials.new("glow"); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"].inputs
    b["Base Color"].default_value = (0, 0, 0, 1); b["Emission Color"].default_value = (*color, 1); b["Emission Strength"].default_value = strength; c.materials.append(m)
    o = add(bpy.data.objects.new("text", c), None, loc); o.rotation_euler = rot; return o, b["Emission Strength"]
_f = {}
def font(w):
    if w not in _f: _f[w] = bpy.data.fonts.load(os.path.join(HERE, "fonts", f"InterDisplay-{w}.ttf"))
    return _f[w]

# ------------------------------------------------------------------ the shots
SHOTS = []
def shot(name, a, b):
    def reg(f): SHOTS.append((name, a, b, f)); return f
    return reg

def no_base():
    """leave out the base and what stands on it, so words over the bottom stay readable"""
    bpy.data.objects["stand"].data = mesh("stand_top", lambda n, g: g == "stand" and n.startswith(HEAD+("back_plate", "post")))

def macro(target, az, el, h, drift, sweep, lens=90, fstop=.35):
    world((.001, .0012, .002)); Arm().pose(math.pi, 0); g = V(target)
    camera(lambda t: (orbit(target, az+drift*t, el, h*(1-.03*t), lens), target, h*(1-.03*t)), fstop)
    a = light((0, 0, 0), (0, 0, 1), 0.5, 210, (.85, .92, 1), 5); n = T1-T0
    p = lambda t: g+V(sweep[0]).lerp(V(sweep[1]), ease(t, 0, n))
    for i in range(3): key(a, "location", i, lambda t, i=i: p(t)[i])
    eu = lambda t: (g-p(t)).to_track_quat("-Z", "Y").to_euler()
    for i in range(3): key(a, "rotation_euler", i, lambda t, i=i: eu(t)[i])
    light(g+V((4, 5, 3)), g, 1, 90, (1, .8, .6), 4)
@shot("1a", 0, 1.5)
def _(): macro((0, -.2, -5.75), 38, 14, 1.5, 5, ((-4, -1.5, 1.5), (4, -2.5, 1)))
@shot("1b", 1.5, 2.75)
def _(): macro((.05, -.06, -.1), -32, 12, 1.0, -5, ((-3, -3, 3), (4, -2, .5)))
@shot("1c", 2.75, 4)
def _(): macro((0, .25, -2.8), 128, 12, 1.5, -6, ((4, 3, 2.5), (2, -4, 1)))

SEE = (0, .6, -1.0)                                                                    # shots 2 and 3 share this view
def hero(t): u = 1-(1-clamp(t/2.35))**2; h = lerp(21, 17.6, u); return orbit(SEE, lerp(-62, 16, u), lerp(16, 5, u), h, 62), SEE, h
@shot("2", 4, 8)
def _(): studio(); Arm().play("swingup.csv", "lqr", lambda t: t); camera(hero)
@shot("3", 8, 10)
def _():
    studio(k=.8); Arm().play("swingup.csv", "lqr", lambda t: 4+t); camera(lambda t: hero(9))
    s = text3d("Pendubot", (0, 0, 0), 3.05)[1]; o = bpy.context.scene.collection.objects["text"]
    p, q, _ = hero(9); d = (V(q)-p).normalized(); r = d.to_track_quat("-Z", "Y"); o.rotation_mode = "QUATERNION"; o.rotation_quaternion = r; o.location = V(q)+d*4.2+(r @ V((.7, 3.1, 0)))
    key(s, "default_value", None, lambda t: 1.6*ease(t, 0, .25))
@shot("4a", 10, 12)
def _():
    studio(k=.7); Arm().play("swingup.csv", "lqr", lambda t: t); g = (0, .55, .05)
    camera(lambda t: (orbit(g, lerp(118, 100, ease(t, 0, 2)), 16, 5.2), g, 5.2), 1.2)
@shot("4b", 12, 14)
def _():
    studio((0, 0, -4), .7); Arm().play("free_elbow.csv", "free", lambda t: .1+t); g = (0, 0, -3.9)
    camera(lambda t: (orbit(g, lerp(-30, -16, ease(t, 0, 2)), 8, 7.6), g, 7.6), 1.6)

@shot("5a", 14, 18)
def _():
    world((.93, .94, .96), 1.15); floor((.9, .9, .92), .35); c = V((0, 0, 0)); root = add(bpy.data.objects.new("root", None))
    light((-14, -16, 14), c, 10, 6500); light((14, -8, 10), c, 5, 3500); light((0, 14, 8), c, 6, 3000)
    amount = lambda t: 1-(1-ease(t, .1, 1.5))**1.5 if t < 2 else 1-ease(t, 3.45, 3.85)
    for k, (name, group) in enumerate(META):
        v = part(k)[0]; m = (v.min(0)+v.max(0))/200
        if group == "board" and name != "board_PCB": continue                          # the board parts move with the board
        if name == "electronics_box": d = V((0, 0, 2.6))
        elif name == "board_PCB": d = V((1.6, -.4, 1.1))
        elif m[2] < -6.4 and "tray" not in name[:6] and not name.startswith("post"):
            d = V((m[0]*.75, (m[1]-1.1)*.75, .35 if name.startswith(("screw", "gusset")) else 0)) if m[2] > -7.55 else V((0, 0, 0))
        elif group == "link2": d = V((0, m[1]*3.2-2.6, 1.1))
        elif group == "link1": d = V((0, m[1]*3.2-(1.0 if name == "link" else .25), 0))
        elif name.startswith(("wire", "cable")): d = V((2.6, 1.2, 0))
        elif name.startswith("post"): d = V((0, 1.9, .9 if "cap" in name else 0))
        else: d = V((m[0]*.9, (m[1]-.3)*1.5, m[2]*.9 if m[2] > -1.6 else 0))
        sel = (lambda n, g, name=name, k=k: (n, g) == (name, group) and META[k] == [n, g]) if group != "board" else (lambda n, g: g == "board")
        me = mesh(f"x{k}", sel); o = add(bpy.data.objects.new(name, me), root); r = random.Random(k).uniform(.92, 1.08)
        for i in range(3):
            if d[i]: key(o, "location", i, lambda t, i=i, d=d, r=r: d[i]*r*amount(t))
    g = (0, 0, .35); camera(lambda t: (orbit(g, lerp(46, 64, ease(t, 0, 4)), lerp(12, 20, ease(t, 0, 4)), lerp(19.4, 21, amount(t))), g, lerp(19.4, 21, amount(t))))

@shot("5b", 18, 20)
def _():
    world((.003, .004, .006)); z = np.load(os.path.join(HERE, "stress.npz")); m = bpy.data.materials.new("stress"); m.use_nodes = True; n, ln = m.node_tree.nodes, m.node_tree.links.new
    me = new_mesh("stress", z["v"]/100, z["t"], [m]); a = me.attributes.new("s", "FLOAT", "POINT"); a.data.foreach_set("value", z["s"]/float(z["peak"]))
    at = n.new("ShaderNodeAttribute"); at.attribute_name = "s"; ramp = n.new("ShaderNodeValToRGB"); e = ramp.color_ramp.elements
    for i, (p, c) in enumerate(((0, (.0, .02, .25)), (.15, (.0, .22, .85)), (.3, (.0, .75, .55)), (.5, (.95, .75, .02)), (.85, (1, .06, .01)))):
        x = e[i] if i < 2 else e.new(p); x.position = p; x.color = (*c, 1)
    b = n["Principled BSDF"].inputs; ln(at.outputs["Fac"], ramp.inputs[0]); ln(ramp.outputs[0], b["Emission Color"]); ln(ramp.outputs[0], b["Base Color"]); b["Metallic"].default_value = .6; b["Roughness"].default_value = .3
    key(b["Emission Strength"], "default_value", None, lambda t: 1.15*ease(t, .1, .7))
    o = add(bpy.data.objects.new("stress", me)); g = V((0, 0, 1.397)); o.rotation_euler = (0, math.radians(35), 0); g = o.rotation_euler.to_matrix() @ g
    light(g+V((-5, 2, 4)), g, 1, 350, WHITE, 6); light(g+V((5, -5, 3)), g, 3, 260)
    camera(lambda t: (orbit(g, lerp(-34, -14, ease(t, 0, 2)), 14, 5.1), g-V((0, 0, .55)), 5.1))

@shot("6", 20, 24)
def _():
    world((.003, .004, .006)); floor(); Arm().pose(0, 0); bpy.data.objects["stand"].data = mesh("stand_nobox", lambda n, g: g in ("stand", "board") and n != "electronics_box")
    c = (1.45, 1.5, -7.36); light((-4, -5, -1), c, 2, 420, (.7, .85, 1)); light((5.5, 5, -4), c, 1.2, 420, (1, .72, .45), 5); light((-2, 6, 2), (0, 2, -2), 2, 900, (.8, .9, 1), 9); light((6, -4, 3), (0, 1, -1), 3, 700)
    P = [(0, (5.6, -4.6, 1.2), (0, 1, .1), 5.5), (1.0, (3.9, -2.6, -3.6), (1.1, 1.4, -6.4), 4.6), (1.9, (2.15, .25, -6.72), (1.5, 1.5, -7.3), 2.6), (2.7, (1.72, .92, -6.80), (1.45, 1.55, -7.36), 1.15), (4.1, (1.38, 1.12, -6.92), (1.30, 1.72, -7.36), 1.0)]
    def path(t):
        i = min(len(P)-2, max(0, bisect.bisect_right([p[0] for p in P], t)-1)); p = [P[max(0, i-1)], P[i], P[i+1], P[min(len(P)-1, i+2)]]; h = p[2][0]-p[1][0]; u = (t-p[1][0])/h
        def hermite(f):
            m1 = (f(p[2])-f(p[0]))/max(1e-9, p[2][0]-p[0][0])*h; m2 = (f(p[3])-f(p[1]))/max(1e-9, p[3][0]-p[1][0])*h
            return (2*u**3-3*u**2+1)*f(p[1])+(u**3-2*u**2+u)*m1+(-2*u**3+3*u**2)*f(p[2])+(u**3-u**2)*m2
        return V([hermite(lambda q: q[1][i]) for i in range(3)]), V([hermite(lambda q: q[2][i]) for i in range(3)]), hermite(lambda q: q[3])
    camera(path, .6); n = bpy.data.materials["board"].node_tree.nodes
    key(n["glow"].inputs[1], "default_value", None, lambda t: 5*ease(t, 1.5, 2.6)); key(n["pulse"].inputs["Phase Offset"], "default_value", None, lambda t: -7*t)

ARMS = (("lqr", "LQR", (.10, .35, 1)), ("pid", "PID", (.05, .9, .55)), ("fuzzy", "Fuzzy", (1, .30, .05)), ("nmpc", "NMPC", (.75, .22, 1)))
CX, CZ = 4.75, 5.95       # half the distance between the arms
def wall(file, sim, view, off=None, on=None):
    """four floating arms, two by two, each with its own light. off = arms whose light and name go out, and when. on = when each name appears"""
    world((.002, .0025, .004)); out = []; add(bpy.data.objects.new("wall", new_mesh("wall", np.array([[-90, 9, -90], [90, 9, -90], [90, 9, 90], [-90, 9, 90]], float), np.array([[0, 1, 2], [0, 2, 3]]), [principled("wall", (.05, .05, .055), 0, .7)])))
    for i, (k, name, col) in enumerate(ARMS):
        c = V(((-1, 1)[i % 2]*CX, 0, (1, -1)[i//2]*CZ)); out.append(Arm(c, "head").play(file, k, sim))
        for x, z in ((-5, 5), (5, -4)): light(c+V((x, 6, z)), c, 2, 1500, col, 9).visible_camera = False
        w = light(c+V((-7, -8, 5)), c, 3, 800, tuple(lerp(x, 1, .8) for x in col), spread=math.radians(60)); light(c+V((6, -7, -2)), c, 1.2, 200, col, 7, math.radians(60)); o, s = text3d(name, c+V((0, -.7, -1.75)), 1.15, .9, tuple(lerp(x, 1, .7) for x in col)); light(c+V((0, 3.5, .3)), c+V((0, 9, .3)), 2, 110, col)
        if off and k in off:
            for q in [x for x in bpy.context.scene.collection.objects if x.type == "LIGHT"][-5:]: key(q.data, "energy", None, lambda t, e=q.data.energy: e*(1-.8*ease(t, off[k], off[k]+.5)))
            key(s, "default_value", None, lambda t: .9*(1-ease(t, off[k]-.3, off[k]))); key(o, "hide_render", None, lambda t: float(t >= off[k]))
        if on: key(s, "default_value", None, lambda t: .9*ease(t, on[k], on[k]+.35)); key(o, "hide_render", None, lambda t: float(t <= on[k]))     # the name comes once the arm stands, so nothing swings across it
    camera(view); return out
G = (0, 0, 2.5)
@shot("7", 24, 32)
def _():
    t, q = motion("swingup.csv"); on = {k: .35+t[np.flatnonzero(np.cos(q[k][0]) < .5)[-1]]+.1 for k, *_r in ARMS}; print("names:", on)
    wall("swingup.csv", lambda t: max(0, t-.35), lambda t: (orbit(G, lerp(-9, 5, ease(t, 0, 8)), 2, lerp(30.5, 29.3, ease(t, 0, 8)), 85), G, lerp(30.5, 29.3, ease(t, 0, 8))), on=on)
@shot("8", 32, 36)
def _():
    wall("push.csv", lambda t: t+.5, lambda t: (orbit(G, lerp(5, 9, ease(t, 0, 4)), 2, 29.3, 85), G, 29.3))     # the push starts 0.5 s in
    f = light((0, -20, 6), (0, 0, 0), 14, 0); key(f.data, "energy", None, lambda t: 4500*math.exp(-max(0, t-.5)*5) if t >= .47 else 0)
@shot("9", 36, 42)
def _():
    t, q = motion("lean32.csv"); fell = {}
    for k, *_r in ARMS:
        i = np.argmax(np.cos(q[k][0]) < 0)
        if np.cos(q[k][0][i]) < 0: fell[k] = 1+2*t[i]
    print("fall:", fell); wall("lean32.csv", lambda t: max(0, t-1)*.5, lambda t: (orbit(G, 0, 2, lerp(29.3, 28.6, ease(t, 0, 6)), 85), G, lerp(29.3, 28.6, ease(t, 0, 6))), fell)

@shot("10", 42, 48)
def _():
    world((.01, .013, .02)); floor(rough=.5); names = sorted(motion("field.csv")[1]); random.Random(4).shuffle(names); n = len(names)
    # twice the real speed for 3 s, then real time while the words are up. Ends at 9.2 s, before the 9.5 s limit of the test, so arms that miss it are still seen missing
    def sim(t): u = max(0, t-3); return 2*min(t, 3)+(2*u-u*u/.8 if u < .4 else .2+u)
    for i in range(200): Arm(((i % 10-4.5)*12.6+(i//10 % 2)*3, (i//10)*11, 0), "lite").play("field.csv", names[i % n], sim)
    light((-90, 230, 70), (0, 90, 0), 40, 900000, (.55, .75, 1), 90); light((95, 240, 60), (0, 90, 0), 40, 800000, (1, .75, .5), 90); light((0, -70, 90), (0, 60, 0), 60, 420000)
    def view(t): u = ease(t, 0, 5.6); return V((lerp(6, 0, u), lerp(-30, -128, u), lerp(1, 92, u**1.3))), V((0, lerp(6, 78, u), lerp(-1, -6, u))), lerp(20, 128, u)
    camera(view)

def wire_box(parent, z0, y, color):
    """the MuJoCo link: a plain box, drawn as glowing edges"""
    m = principled("lines", (0, 0, 0), emit=color, strength=7); x, h = .254, .032; c = [V((sx*x, y+sy*h, z0+sz*L)) for sx in (-1, 1) for sy in (-1, 1) for sz in (0, 1)]
    for a in range(8):
        for b in (a ^ 1, a ^ 2, a ^ 4):
            if b > a:
                cu = bpy.data.curves.new("edge", "CURVE"); cu.dimensions = "3D"; cu.bevel_depth = .022; s = cu.splines.new("POLY"); s.points.add(1)
                for p, v in zip(s.points, (c[a], c[b])): p.co = (*v, 1)
                cu.materials.append(m); add(bpy.data.objects.new("edge", cu), parent)
@shot("11a", 48, 50)
def _():
    studio((0, 0, 0), .8); x = lambda t: 3.0*(1-ease(t, .25, 1.35)); sim = lambda t: t+.15
    a = Arm(stand="head").play("swingup.csv", "lqr", sim); key(a.root, "location", 0, lambda t: -x(t))
    b = Arm(stand=None); key(b.root, "location", 0, x); b.play("mujoco.csv", "lqr", sim)
    b.j1.data = b.j2.data = bpy.data.meshes.new("empty"); wire_box(b.j1, 0, -.032, (.1, .85, 1)); wire_box(b.j2, 0, -.175, (.1, .85, 1))
    g = (0, 0, 0); camera(lambda t: (orbit(g, lerp(-14, -4, ease(t, 0, 2)), 4, 16.5), g, 16.5))
@shot("11b", 50, 52)
def _():
    world((.003, .003, .006)); floor(); Arm().play("learned.csv", "learned", lambda t: t); no_base(); g = (0, .3, -.35)
    light((-12, 9, 9), g, 2.5, 14000, VIOLET, 18); light((12, 10, 9), g, 2.5, 11000, (.3, .5, 1), 18); light((-8, -14, 11), g, 8, 5000, (.85, .75, 1)); light((12, -8, 4), g, 3, 2500, VIOLET, 14)
    camera(lambda t: (orbit(g, lerp(28, 12, ease(t, 0, 2)), 6, 14.4), g, 14.4))

@shot("12", 52, 56)
def _():
    world((.004, .005, .008)); floor(z=-5.2); W, H = 5.53, 8.0; root = add(bpy.data.objects.new("screen", None))
    m = bpy.data.materials.new("demo"); m.use_nodes = True; n, ln = m.node_tree.nodes, m.node_tree.links.new; b = n["Principled BSDF"].inputs
    im = n.new("ShaderNodeTexImage"); im.image = bpy.data.images.load(os.path.join(HERE, "web_demo.mp4")); im.image.source = "MOVIE"; u = im.image_user; u.frame_duration = 120; u.frame_start = round(T0*FPS)+1; u.use_auto_refresh = True; im.extension = "EXTEND"
    b["Base Color"].default_value = (0, 0, 0, 1); b["Roughness"].default_value = .25; ln(im.outputs[0], b["Emission Color"]); b["Emission Strength"].default_value = 1.7
    def slab(name, w, h, r, y0, y1, mats, uv=False):
        k = 12; ring = [(sx*(w/2-r)+r*math.cos(a), sz*(h/2-r)+r*math.sin(a)) for sx, sz, a0 in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)) for a in [math.radians(a0+90*i/k) for i in range(k+1)]]; q = len(ring)
        me = bpy.data.meshes.new(name); me.from_pydata([(x, y0, z) for x, z in ring]+[(x, y1, z) for x, z in ring], [], [list(range(q))]+([] if uv else [[q+i for i in range(q)][::-1]]+[[i, i+q, (i+1) % q+q, (i+1) % q] for i in range(q)]))
        for x in mats: me.materials.append(x)
        if uv:
            l = me.uv_layers.new(); [setattr(l.data[i], "uv", (ring[me.loops[i].vertex_index][0]/w+.5, ring[me.loops[i].vertex_index][1]/h+.5)) for i in range(len(me.loops))]
        return add(bpy.data.objects.new(name, me), root)
    slab("frame", W+.34, H+.34, .42, 0, .3, [principled("frame", (.03, .03, .035), .9, .25)]); slab("demo", W, H, .27, -.012, -.012, [m], True)
    light((-9, 7, 7), (0, 0, 0), 2, 2600, (.7, .85, 1), 14); light((9, 8, 7), (0, 0, 0), 2, 2600, (1, .8, .6), 14)
    g = (0, 0, .75); camera(lambda t: (orbit(g, lerp(-26, -8, 1-(1-clamp(t/4))**2), 5, lerp(12.8, 11.6, ease(t, 0, 4))), g, lerp(12.8, 11.6, ease(t, 0, 4))))

@shot("13", 56, 60)
def _():
    studio(k=.75); Arm().play("swingup.csv", "lqr", lambda t: 6+.9*t); no_base()   # no base behind the credits
    h = lambda t: lerp(13.6, 12.9, t/4); g = lambda t: (0, .6, lerp(.05, .2, t/4)); camera(lambda t: (orbit(g(t), 16, 4, h(t), 62), g(t), h(t)))
    for x in [x for x in bpy.context.scene.collection.objects if x.type == "LIGHT"]: key(x.data, "energy", None, lambda t, e=x.data.energy: e*(1-ease(t, 3.4, 3.95)))

# ------------------------------------------------------------------ words: start, end, text, height on screen (-5 to 5), size, weight
SIM, MADE = "Simulated motion, assumed values", "Design only, not built"
def standing():
    """the words of shot 10: how many of the 200 realistic swing-ups worked, counted from MATLAB's check.csv"""
    f = os.path.join(A.motion or os.path.join(HERE, "motion"), "check.csv")
    if not os.path.exists(f): print("no check.csv yet, so shot 10 says XXX"); return "XXX of 200 stand."
    rows = [x.strip().split(",") for x in open(f)][1:]; real = [float(x[2]) for x in rows if x[0] == "realistic swing-up"]
    lean = {x[1]: float(x[2]) for x in rows if "lean" in x[0]}
    if len(real) != 200: raise SystemExit(f"check.csv has {len(real)} realistic swing-ups, not 200. Run export_video_motions again.")
    if [k for k, v in lean.items() if v == v] != ["nmpc"]: raise SystemExit("check.csv: 'Only NMPC stands.' is not true any more. Change the words of shot 9.")
    k = sum(x <= 9.5 for x in real); print("shot 10:", k, "of 200"); return "200 for 200." if k == 200 else f"{k} of 200 stand."
STAND = standing() if A.layer == "words" else ""
WORDS = [
    (10.05, 11.95, "One motor.", -3.3, 1.02, "Bold"), (12.05, 13.95, "Two joints.", -3.3, 1.02, "Bold"),
    (14.5, 17.9, "Every part, designed.", 4.0, .72, "Bold"), (18.1, 19.95, "Stress checked.", -3.3, .92, "Bold"),
    (21.6, 23.95, "Its own\ncircuit board.", 3.1, .88, "Bold"), (24.1, 26.6, "Four ways to balance.", 3.75, .72, "Bold"),
    (32.05, 33.4, "Push it.", 3.75, .9, "Bold"), (33.5, 35.95, "It recovers.", 3.75, .9, "Bold"),
    (36.05, 38.4, "30° lean.", 3.75, .9, "Bold"), (38.9, 41.95, "Only NMPC stands.", 3.75, .8, "Bold"),
    (42.1, 44.4, "Noise. Delay. Friction.", 3.75, .66, "Bold"), (45, 47.95, STAND, 3.95, .85, "Bold"),
    (48.05, 49.95, "Two physics engines.\nSame motion.", -3.55, .68, "Bold"), (50.05, 51.95, "And one that\ntaught itself.", -3.4, .85, "Bold"),
    (52.2, 55.95, "Try it yourself.", 3.95, .9, "Bold"),
    (56.3, 59.9, "Pendubot", -1.35, 1.25, "Bold"), (56.9, 59.9, "It exists only in simulation.", -2.25, .46, "SemiBold"),
    (57.4, 59.9, "Wesley Hon and Joyce Xu", -3.15, .38, "Medium"), (57.4, 59.9, "honwesley.github.io/honwesley-portfolio", -3.68, .29, "Medium")]
SMALL = [(0, 4, MADE), (4, 14, SIM), (14, 18, MADE), (18, 20, "Finite element result, assumed masses"), (20, 24, MADE), (24, 37, SIM), (37, 42, SIM+". Shown at half speed"), (42, 45.2, SIM+". Shown at 2x speed"), (45.2, 48, SIM),
         (48, 50, SIM+". MuJoCo: cloud run"), (50, 52, SIM+". Trained in MuJoCo"), (52, 56, "Web demo, simulated"), (56, 60, SIM+"\nMusic: Voltaic by Kevin MacLeod, CC BY 4.0, edited")]
DARK_ON_WHITE = (14, 18)
def words_layer(frs, out):
    sc = bpy.context.scene; sc.render.film_transparent = True; sc.view_settings.view_transform = "Standard"; d = bpy.data.cameras.new("c"); d.type = "ORTHO"; d.sensor_fit = "VERTICAL"; d.ortho_scale = 10
    sc.camera = add(bpy.data.objects.new("c", d), None, (0, 0, 10)); items = []
    for a, b, s, y, size, w in WORDS+[(a, b, s, -4.66, .235, "SemiBold") for a, b, s in SMALL]:
        o, _ = text3d(s, (0, y, 0), size, rot=(0, 0, 0)); o.data.font = font(w); o.data.space_line = .95; m = o.data.materials[0]; t = m.node_tree; n = t.nodes; n.clear()
        e = n.new("ShaderNodeEmission"); tr = n.new("ShaderNodeBsdfTransparent"); mx = n.new("ShaderNodeMixShader"); t.links.new(tr.outputs[0], mx.inputs[1]); t.links.new(e.outputs[0], mx.inputs[2]); t.links.new(mx.outputs[0], n.new("ShaderNodeOutputMaterial").inputs[0])
        g = .03 if DARK_ON_WHITE[0] <= a < DARK_ON_WHITE[1] else 1; small = size < .25
        if small: g = .08 if g < 1 else .85
        e.inputs[0].default_value = (g, g, g, 1); items.append((o, mx.inputs[0], a, b, small))
    # soft dark band behind the small print, so it stays readable over bright parts
    me = bpy.data.meshes.new("band"); me.from_pydata([(-5, -5.1, -1), (5, -5.1, -1), (5, -3.7, -1), (-5, -3.7, -1)], [], [(0, 1, 2, 3)]); band = add(bpy.data.objects.new("band", me)); m = bpy.data.materials.new("band"); m.use_nodes = True
    t = m.node_tree; n = t.nodes; n.clear(); co = n.new("ShaderNodeNewGeometry"); sp = n.new("ShaderNodeSeparateXYZ"); mr = n.new("ShaderNodeMapRange"); mr.interpolation_type = "SMOOTHSTEP"
    for i, v in ((1, -3.7), (2, -4.6), (3, 0), (4, .72)): mr.inputs[i].default_value = v
    e = n.new("ShaderNodeEmission"); e.inputs[1].default_value = 0; tr = n.new("ShaderNodeBsdfTransparent"); mx = n.new("ShaderNodeMixShader"); me.materials.append(m)
    for a, b in ((co.outputs["Position"], sp.inputs[0]), (sp.outputs[1], mr.inputs[0]), (mr.outputs[0], mx.inputs[0]), (tr.outputs[0], mx.inputs[1]), (e.outputs[0], mx.inputs[2]), (mx.outputs[0], n.new("ShaderNodeOutputMaterial").inputs[0])): t.links.new(a, b)
    last = None
    for f in frs:
        t = (f-1)/FPS; band.hide_render = DARK_ON_WHITE[0] <= t < DARK_ON_WHITE[1]; state = [band.hide_render]; p = os.path.join(out, f"{f:04d}.png")
        for o, mix, a, b, small in items:
            k = 0 if not a <= t < b-1e-6 else 1 if small else min(ease(t, a-.001, a+.13), 1-ease(t, b-.12, b)); o.hide_render = k <= 0; mix.default_value = k; s = 1 if small else 1.06-.06*(1-(1-clamp((t-a)/.35))**3)
            o.scale = (s, s, s); state.append((round(k, 3), round(s if k else 0, 4)))
        if os.path.exists(p): last = None; continue
        if last and last[0] == state: shutil.copy(last[1], p); continue
        sc.render.filepath = p; bpy.ops.render.render(write_still=True); last = (state, p)

# ------------------------------------------------------------------ rendering
def settings(sc):
    r = sc.render; r.resolution_x, r.resolution_y, r.resolution_percentage, r.fps = 1080, 1350, A.scale, FPS; r.image_settings.file_format = "PNG"; r.image_settings.color_mode = "RGBA" if A.layer == "words" else "RGB"
    r.use_motion_blur = A.layer == "picture"; r.motion_blur_shutter = .5; r.use_persistent_data = True; r.use_overwrite = False
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - Medium High Contrast"
    if A.engine == "eevee" and A.layer == "picture": r.engine = "BLENDER_EEVEE"; sc.eevee.taa_render_samples = A.samples or 32; sc.eevee.use_raytracing = True; return
    r.engine = "CYCLES"; c = sc.cycles; c.samples = 8 if A.layer == "words" else A.samples or 96; c.use_denoising = A.layer == "picture"; c.max_bounces = 6; c.sample_clamp_indirect = 4; c.caustics_reflective = c.caustics_refractive = False
    if not A.cpu:
        p = bpy.context.preferences.addons["cycles"].preferences
        for kind in ("METAL", "OPTIX", "CUDA", "HIP"):
            try: p.compute_device_type = kind; p.get_devices()
            except TypeError: continue
            if any(d.type == kind for d in p.devices):
                for d in p.devices: d.use = d.type == kind
                c.device = "GPU"; print("rendering on", kind); break
def build(name, a, b, f):
    global T0, T1
    bpy.ops.wm.read_factory_settings(use_empty=True); _f.clear(); T0, T1 = a, b; settings(bpy.context.scene); f(); print("built shot", name, flush=True)
def main():
    if A.list:
        for n, a, b, _ in SHOTS: print(f"{n:>4}  {a:>5} to {b:<5} s   frames {round(a*FPS)+1} to {round(b*FPS)}")
        return
    if A.shot: s = next((s for s in SHOTS if s[0] == A.shot), None) or sys.exit("No shot "+A.shot+". Use --list."); want = range(round(s[1]*FPS)+1, round(s[2]*FPS)+1)
    else:
        want = []
        for x in (A.frames or f"1-{60*FPS}").split(","): p = x.split("-"); want += range(int(p[0]), int(p[-1])+1)
    want = [f for f in sorted(set(want)) if 1 <= f <= 60*FPS]; out = os.path.abspath(A.out or os.path.join(HERE, "render", A.layer)); os.makedirs(out, exist_ok=True)
    if A.layer == "words": bpy.ops.wm.read_factory_settings(use_empty=True); settings(bpy.context.scene); words_layer(want, out); return
    for n, a, b, f in SHOTS:
        mine = [x for x in want if round(a*FPS)+1 <= x <= round(b*FPS)]
        if not mine or not A.save and all(os.path.exists(os.path.join(out, f"{x:04d}.png")) for x in mine): continue
        build(n, a, b, f); sc = bpy.context.scene; sc.render.filepath = os.path.join(out, "####"); i = 0
        if A.save: bpy.ops.file.pack_all(); sc.frame_set(mine[0]); bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(A.save)); print("saved", A.save)
        while i < len(mine):                                                            # unbroken runs of frames, so data stays loaded
            j = i
            while j+1 < len(mine) and mine[j+1] == mine[j]+1: j += 1
            sc.frame_start, sc.frame_end = mine[i], mine[j]; bpy.ops.render.render(animation=True); i = j+1
main()
