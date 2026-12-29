"""Cut the 30 second video from the pictures and words of the 60 second one. No 3D rendering, no ffmpeg needed.

    blender -b --factory-startup --python-exit-code 1 --python video/make_short.py -- DIR OUT.mp4 [quality]

DIR has picture/0001.png to 1800.png and words/0001.png to 1800.png from scene.py. quality: PERC_LOSSLESS (default), HIGH, MEDIUM.
Rerun it after rendering shots again. Times are seconds in the 60 second video.
"""
import os, sys, tempfile, wave
import aud, bpy, numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); FPS, S = 30, 48000
CUTS = [(2, 4),          # dark close-ups
        (4, 10),         # swing-up, "Pendubot"
        (14, 18),        # "Every part, designed."
        (22, 24),        # "Its own circuit board."
        (24.35, 26.35),  # "Four ways to balance." skips the 0.35 s where the arms hang still
        (36, 42),        # "30 deg lean." "Only NMPC stands."
        (42.5, 46.5),    # "Noise. Delay. Friction." "199 of 200 stand."
        (56, 60)]        # end card
MUSIC = [(2, 10), (14, 22), (36, 46), (56, 60)]   # every piece starts and ends on a bar line (2 s a bar)

argv = sys.argv[sys.argv.index("--")+1:]; D, out = map(os.path.abspath, argv[:2]); quality = argv[2] if len(argv) > 2 else "PERC_LOSSLESS"
length = round(sum(b-a for a, b in CUTS), 6); assert length == sum(b-a for a, b in MUSIC), "pictures and music differ in length"
names = [f"{f:04d}.png" for a, b in CUTS for f in range(round(a*FPS)+1, round(b*FPS)+1)]; N = len(names); assert N == length*FPS
for k in ("picture", "words"):
    miss = [n for n in names if not os.path.exists(os.path.join(D, k, n))]
    if miss: sys.exit(f"missing {len(miss)} {k}, for example {miss[0]}")

# music: join the pieces with 20 ms crossfades that end on the bar line, so the hits stay sharp
x = aud.Sound(os.path.join(HERE, "music.mp3")).resample(S, 3).data(); F = int(.02*S); y = np.zeros((int(length*S), 2)); at = 0
for a, b in MUSIC:
    n = int((b-a)*S); i = int(a*S); p = x[i-F:i+n].astype(float); p = np.vstack([p, np.zeros((n+F-len(p), 2))])
    p[:F] *= np.linspace(0, 1, F)[:, None]
    if at+n < len(y): p[-F:] *= np.linspace(1, 0, F)[:, None]
    lo = max(0, at-F); y[lo:at+n] += p[lo-(at-F):]; at += n
print("music peak", round(float(np.abs(y).max()), 3)); tmp = os.path.join(tempfile.mkdtemp(), "music.wav")
with wave.open(tmp, "wb") as w: w.setnchannels(2); w.setsampwidth(2); w.setframerate(S); w.writeframes((np.clip(y, -1, 1)*32767).astype("<i2").tobytes())

bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; r = sc.render
r.resolution_x, r.resolution_y, r.resolution_percentage, r.fps, r.fps_base = 1080, 1350, 100, FPS, 1
sc.frame_start, sc.frame_end = 1, N; sc.view_settings.view_transform = "Standard"; sc.view_settings.look = "None"
strips = sc.sequence_editor_create().strips
for ch, k in ((1, "picture"), (2, "words")):
    s = strips.new_image(k, os.path.join(D, k, names[0]), ch, 1)
    for n in names[1:]: s.elements.append(n)
    s.frame_final_duration = N; s.colorspace_settings.name = "sRGB"
    if ch == 2: s.blend_type = "ALPHA_OVER"
strips.new_sound("music", tmp, 3, 1)
f = r.image_settings
if hasattr(f, "media_type"): f.media_type = "VIDEO"
f.file_format = "FFMPEG"; g = r.ffmpeg; g.format = "MPEG4"; g.codec = "H264"; g.constant_rate_factor = quality; g.ffmpeg_preset = "GOOD"
g.audio_codec = "AAC"; g.audio_bitrate = 192; g.audio_mixrate = S
r.use_file_extension = False; r.use_sequencer = True; r.filepath = out
bpy.ops.render.render(animation=True); print("wrote", out, N, "frames", os.path.getsize(out), "bytes")
