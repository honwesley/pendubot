"""The 15 second video: one continuous zoom, no cuts. Uses the finished pictures of the 60 second one, no 3D rendering.

    python video/make_zoom.py PICTURES OUT_FOLDER            draws 450 pictures, copies the music (needs numpy, Pillow)
    blender -b --factory-startup --python-exit-code 1 --python video/make_zoom.py -- OUT_FOLDER OUT.mp4 [quality]

PICTURES is the folder with 0001.png to 1800.png from scene.py.
Every move dives into a spot in the picture, and the next shot grows out of that spot.
"""
import csv, math, os, shutil, sys, wave
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); FPS, W, H, S, LEN = 30, 1080, 1350, 48000, 15

SIM, MADE = "Simulated motion, assumed values", "Design only, not built"
def standing():
    rows = [r for r in csv.reader(open(os.path.join(HERE, "motion", "check.csv")))][1:]; real = [float(r[2]) for r in rows if r[0] == "realistic swing-up"]
    lean = [r[1] for r in rows if "lean" in r[0] and float(r[2]) == float(r[2])]; assert len(real) == 200 and lean == ["nmpc"], "check.csv changed: check the words"
    k = sum(x <= 9.5 for x in real); return "200 for 200." if k == 200 else f"{k} of 200 stand."
# from, to: when the shot is on screen. src: second in the 60 s video. into: the spot (x, y) the NEXT shot grows out of, start: its size there.
# mine: the point of this shot that sits on that spot (default: the middle). words: from, to, text, height (-5 to 5), size, weight
SHOTS = [
    dict(a=0, b=3, src=4.17, into=(523, 598), start=.10, small=[(0, SIM)], words=[]),
    dict(a=1.9, b=5, src=14.1, into=(705, 1085), start=.10, small=[(0, MADE)], dark=True, words=[(2.95, 5, "Every part, designed.", 4.0, .72, "Bold")]),
    dict(a=3.9, b=7, src=20.9, into=(800, 1090), start=.12, small=[(0, MADE)], words=[(4.95, 7, "Its own\ncircuit board.", 3.1, .88, "Bold")]),
    dict(a=5.9, b=10, src=36.35, into=(758, 945), start=.10, small=[(0, SIM), (6.55, SIM+". Shown at half speed")],
         words=[(6.85, 8.0, "30° lean.", 3.75, .9, "Bold"), (8.1, 10, "Only NMPC stands.", 3.75, .8, "Bold")]),
    dict(a=8.9, b=13, src=42.65, into=(655, 1028), start=.135, mine=(520, 390), small=[(0, SIM+". Shown at 2x speed"), (11.45, SIM)],
         words=[(9.95, 11.15, "Noise. Delay. Friction.", 3.75, .66, "Bold"), (11.25, 13, standing, 3.95, .85, "Bold")]),
    dict(a=12.15, b=15, src=56.2, small=[(0, SIM)], words=[(12.95, 16, "Pendubot", -1.35, 1.25, "Bold"),
         (13.1, 16, "Wesley Hon and Joyce Xu", -2.45, .38, "Medium"), (13.1, 16, "honwesley.github.io/honwesley-portfolio", -3.05, .29, "Medium")])]
K, GAP = .66, 1.44                                              # text size and line gap that match scene.py
SMALL_PRINT = False                                             # the small lines at the bottom. Off: Wesley's choice
PUSH = .035                                                     # slow zoom that never stops, per second

def ease(x): x = min(1, max(0, x)); return x*x*x*(x*(6*x-15)+10)
def glide(x): x = min(1, max(0, x)); return .5*(x*x*(3-2*x))+.5*(.5-.5*math.cos(math.pi*x))      # softer than ease, for the dives
def smooth(x): x = min(1, max(0, x)); return x*x*(3-2*x)
def draw(jobs):
    from PIL import Image, ImageDraw, ImageFilter, ImageFont
    pics, out, frames = jobs; C = np.array([W/2, H/2]); yy, xx = np.mgrid[0:H, 0:W]
    qx, qy = np.meshgrid(np.arange(W//4)*4+2, np.arange(H//4)*4+2); near = np.clip(np.minimum(np.minimum(qx, W-qx)/(W/2), np.minimum(qy, H-qy)/(H/2))/.10, 0, 1)
    near = Image.fromarray((near*near*(3-2*near)*255).astype(np.uint8)).resize((W, H), Image.BILINEAR)      # fades the picture into its own blurred surroundings
    fonts, cache, wide = {}, {}, {}
    def label(im, text, y, size, weight, alpha, color, pop=1.0, shadow=False):
        px = size*H/10*pop*K; f = fonts.setdefault((weight, round(px, 1)), ImageFont.truetype(os.path.join(HERE, "fonts", f"InterDisplay-{weight}.ttf"), px))
        layer = Image.new("L", im.size); d = ImageDraw.Draw(layer); lines = text.split("\n"); gap = px*GAP; cy = H/2-y*H/10-(len(lines)-1)*gap/2
        for i, s in enumerate(lines): d.text((W/2, cy+px*.36+i*gap), s, font=f, fill=255, anchor="ms")
        m = np.asarray(layer).astype(np.float32)/255*alpha
        return Image.composite(Image.new("RGB", im.size, color), im, Image.fromarray((m*255).astype(np.uint8)))
    def shot(i, t):
        q = SHOTS[i]; n = min(1800, int(round((q["src"]+(t-q["a"]))*FPS))+1); key = (i, n)
        if key in cache: return cache[key]
        im = Image.open(os.path.join(pics, f"{n:04d}.png")).convert("RGB"); nxt = SHOTS[i+1]["a"] if i+1 < len(SHOTS) else 99
        for a, b, s, y, size, w in q["words"]:
            if a <= t < b:
                k = ease((t-a)/.13+.15)*(1-smooth((t-(b if b < q["b"] else nxt+.45)+.12)/.12)) if b < 15 else ease((t-a)/.13+.15)
                if k > 0: im = label(im, s() if callable(s) else s, y, size, w, k, (8, 8, 8) if q.get("dark") else (255, 255, 255), 1.06-.06*(1-(1-min(1, (t-a)/.35))**3))
        cache.clear() if len(cache) > 3 else None; cache[key] = im; return im
    def warp(im, scale, off):                                   # screen = scale*picture+off
        if scale < .6:                                          # shrink cleanly first
            z = max(scale, 1/64); sm = im.resize((max(2, round(W*z)), max(2, round(H*z))), Image.LANCZOS if im.mode == "RGB" else Image.BOX); r = (sm.width/W, sm.height/H)
        else: sm, r = im, (1, 1)
        return sm.transform((W, H), Image.AFFINE, (r[0]/scale, 0, -off[0]*r[0]/scale, 0, r[1]/scale, -off[1]*r[1]/scale), Image.BICUBIC)
    def around(key, im):                                        # the picture's border colors carried on outwards, 3 x 3 pictures big, soft
        if key not in wide:
            wide.clear() if len(wide) > 3 else None; a = np.asarray(im.resize((W//8, H//8), Image.BOX)); a = np.pad(a, ((H//8, H//8), (W//8, W//8), (0, 0)), "edge")
            wide[key] = Image.fromarray(a).filter(ImageFilter.GaussianBlur(9))
        return wide[key]
    def place(t):
        """scale and offset of every shot on screen at time t. The next shot is glued to a spot of the one before"""
        on = [i for i, q in enumerate(SHOTS) if q["a"] <= t < q["b"]] or [len(SHOTS)-1]; res = []
        top = on[-1]; q = SHOTS[top]; focus = np.array(q.get("into", (520, 390)), float)
        land = SHOTS[top-1]["b"] if top else 0; push = math.exp(PUSH*(t-land)) if len(on) == 1 or top == 0 else 1.0
        if len(on) == 1: return [(top, push, focus*(1-push), 1.0, 1.0)]
        prev = SHOTS[on[0]]; u = (t-q["a"])/(prev["b"]-q["a"]); s = prev["start"]**(1-glide(u)); push = math.exp(PUSH*(t-land)); s *= push
        mine = np.array(q.get("mine", prev.get("mine", C)) if False else prev.get("mine", C), float); spot = np.array(prev["into"], float)
        l0 = SHOTS[on[0]-1]["b"] if on[0] else 0; k0 = math.exp(PUSH*(q["a"]-l0)); home = spot*(1-k0)      # where the earlier shot stood when the dive began
        start = prev["start"]*math.exp(PUSH*(q["a"]-land)); k = s/start*k0                                   # both grow together
        p0 = spot                                                                                            # the spot does not move under the slow push
        e = (s-start)/(1-start); at = p0+(mine-p0)*e                                                         # the spot travels to where it belongs
        return [(on[0], k, at-k*spot, 1.0, 1.0), (top, s, at-s*mine, smooth(u/.45), u)]
    for n in frames:
        t = n/FPS; busy = sum(q["a"] <= t < q["b"] for q in SHOTS) > 1; N = 9 if busy else 1; acc = np.zeros((H, W, 3), np.float32)
        for j in range(N):
            tt = t+(j/N)*.5/FPS; ly = place(tt); img = None
            for i, s, off, al, u in ly:
                pic = warp(shot(i, t), s, off)
                if img is None: img = np.asarray(pic).astype(np.float32); continue
                bg = around((i, u > 0 and round(t*FPS)), shot(i, t)); g = bg.width/(3*W), bg.height/(3*H); ox, oy = off[0]-W*s, off[1]-H*s
                bg = np.asarray(bg.transform((W, H), Image.AFFINE, (g[0]/s, 0, -ox*g[0]/s, 0, g[1]/s, -oy*g[1]/s), Image.BILINEAR)).astype(np.float32)
                x = smooth((s-.8)/.2); m = np.asarray(warp(near.point(lambda v: v+(255-v)*x), s, off)).astype(np.float32)[..., None]/255; full = bg*(1-m)+np.asarray(pic)*m
                r = np.hypot((xx-off[0]-s*W/2)/(s*W/2), (yy-off[1]-s*H/2)/(s*H/2)); v = min(1, max(0, (u-.30)/.55))**1.6; lo, hi = .15+2.4*v, .95+3.0*v       # a soft round opening that outgrows the screen
                m = np.clip((hi-r)/(hi-lo), 0, 1); m = (m*m*(3-2*m)*al).astype(np.float32)[..., None]; img = img*(1-m)+full*m
            acc += img
        cur = [i for i, q in enumerate(SHOTS) if q["a"] <= t < q["b"]]; band = [0.0 if SHOTS[i].get("dark") else 1.0 for i in cur]      # darker foot, so the small print stays readable
        u = (t-SHOTS[cur[-1]]["a"])/(SHOTS[cur[0]]["b"]-SHOTS[cur[-1]]["a"]) if len(cur) > 1 else 1; band = band[0]+(band[-1]-band[0])*smooth((u-.45)/.3)
        if SMALL_PRINT: acc *= (1-.55*band*np.clip((np.arange(H)-1150)/130, 0, 1)**1.5).astype(np.float32)[:, None, None]
        im = Image.fromarray(np.clip(acc/N+.5, 0, 255).astype(np.uint8))
        i = cur[-1]                         # small print stays put on the screen
        if len(cur) > 1 and (t-SHOTS[i]["a"])/(SHOTS[cur[0]]["b"]-SHOTS[i]["a"]) < .62: i = cur[0]
        s = [x for a, x in SHOTS[i]["small"] if a <= t][-1]; dark = SHOTS[i].get("dark")
        for k, line in enumerate(s.split("\n") if SMALL_PRINT else []): im = label(im, line, -4.66-.27*k+(.2 if "\n" in s else 0), .235, "SemiBold", 1.0, (8, 8, 8) if dark else (255, 255, 255))
        im.save(os.path.join(out, f"{n+1:04d}.png"), compress_level=1)
    return len(frames)

def music(out):
    """music_15s.wav is finished: exactly 15 s, hits and swooshes included, last note with the end card. Made by make_music_15s.py, license in MUSIC.md"""
    src = os.path.join(HERE, "music_15s.wav"); w = wave.open(src); assert w.getnframes() == LEN*w.getframerate(), "music_15s.wav is not 15 s"; w.close()
    shutil.copy(src, os.path.join(out, "music.wav"))

def encode(src, out, quality="PERC_LOSSLESS"):
    import bpy
    N = LEN*FPS; bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; r = sc.render
    r.resolution_x, r.resolution_y, r.resolution_percentage, r.fps, r.fps_base = W, H, 100, FPS, 1; sc.frame_start, sc.frame_end = 1, N
    sc.view_settings.view_transform = "Standard"; sc.view_settings.look = "None"; st = sc.sequence_editor_create().strips
    s = st.new_image("p", os.path.join(src, "0001.png"), 1, 1); [s.elements.append(f"{i:04d}.png") for i in range(2, N+1)]; s.frame_final_duration = N; s.colorspace_settings.name = "sRGB"
    st.new_sound("music", os.path.join(src, "music.wav"), 2, 1); f = r.image_settings
    if hasattr(f, "media_type"): f.media_type = "VIDEO"
    f.file_format = "FFMPEG"; g = r.ffmpeg; g.format = "MPEG4"; g.codec = "H264"; g.constant_rate_factor = quality; g.ffmpeg_preset = "GOOD"; g.audio_codec = "AAC"; g.audio_bitrate = 192; g.audio_mixrate = S
    r.use_file_extension = False; r.use_sequencer = True; r.filepath = out; bpy.ops.render.render(animation=True); print("wrote", out, os.path.getsize(out), "bytes")

if __name__ == "__main__":
    if "--" in sys.argv: p = sys.argv[sys.argv.index("--")+1:]; encode(os.path.abspath(p[0]), os.path.abspath(p[1]), *p[2:])
    else:
        from concurrent.futures import ProcessPoolExecutor
        pics, out = map(os.path.abspath, sys.argv[1:3]); os.makedirs(out, exist_ok=True); music(out)
        want = [int(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else list(range(LEN*FPS)); k = 24
        with ProcessPoolExecutor(5) as ex: print("pictures:", sum(ex.map(draw, [(pics, out, want[i:i+k]) for i in range(0, len(want), k)])))
