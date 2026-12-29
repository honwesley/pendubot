"""Cut "Voltaic" by Kevin MacLeod to the 60 second video: music.mp3.

    pip install numpy scipy soundfile        (and ffmpeg)
    python make_music.py                     downloads the track if voltaic_original.mp3 is not here

120 beats a minute, so every cut of the video lands on a beat. License CC BY 4.0: see MUSIC.md for the credit.
The low hits and the two rising swooshes are made here, everything else is from the track.
"""
import os, subprocess
import numpy as np, soundfile as sf
from scipy.signal import butter, sosfiltfilt
HERE = os.path.dirname(os.path.abspath(__file__)); S = 48000; src = os.path.join(HERE, "voltaic_original.mp3"); wav = os.path.join(HERE, "render_tmp.wav")
if not os.path.exists(src): subprocess.run(["curl", "-sfL", "-o", src, "https://incompetech.com/music/royalty-free/mp3-royaltyfree/Voltaic.mp3"], check=True)
subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", src, "-ar", str(S), wav], check=True); x = sf.read(wav)[0]; os.remove(wav)
out = np.zeros((60*S, 2)); F = int(.006*S)
def put(at, start, length, gain=1.0, shift=.024, low=None):
    """track from start (its own bar line + shift) to the video at 'at', both in seconds. gain: number or (from, to) in dB"""
    n = int(length*S)+F; a = int((start+shift)*S)-F; y = x[a:a+n+F].copy(); y = np.vstack([y, np.zeros((n+F-len(y), 2))])
    if low: y = sosfiltfilt(butter(2, low, fs=S, output="sos"), y, axis=0)
    g = np.linspace(*gain, len(y)) if isinstance(gain, tuple) else np.full(len(y), 20*np.log10(gain)); y *= (10**(g/20))[:, None]
    y[:F] *= np.linspace(0, 1, F)[:, None]; y[-F:] *= np.linspace(1, 0, F)[:, None]; i = int(at*S)-F
    if i < 0: y, i = y[-i:], 0
    e = min(len(out), i+len(y)); out[i:e] += y[:e-i]
def hit(at, gain): t = np.arange(int(1.6*S))/S; y = np.sin(2*np.pi*(38*t+34*.09*(1-np.exp(-t/.09))))*np.exp(-t/.45)*np.minimum(1, t/.004)*gain; i = int(at*S); e = min(len(out), i+len(y)); out[i:e] += y[:e-i, None]
def rise(a, b, gain):
    n = int((b-a)*S); r = np.random.default_rng(1).standard_normal((n, 2)); u = np.linspace(0, 1, n)[:, None]
    lo, hi = (sosfiltfilt(butter(2, f, "band", fs=S, output="sos"), r, axis=0) for f in ([300, 1500], [2000, 9000])); y = (lo*(1-u)+hi*u)*u**2.5; out[int(a*S):int(a*S)+n] += gain*y/np.abs(y).max()
put(0, 140, 4, (-15, -5), .076)                 # shot 1: no bass, fading in
put(4, 6, 10, .88)                              # shots 2 to 4: the plain groove
put(14, 16, 22)                                 # shots 5 to 8: everything comes in on the white shot
put(36, 58, 2, (-12, -22), low=380)             # shot 9: the arms freeze, music drops away
put(38, 60, 4, (-14, -3), .044)                 # building back up
put(42, 176, 18, 1.06, .076)                    # shot 10 to the end: the track's own finale, last note at 58 s
hit(4, .5); hit(36, .42); hit(42, .55); hit(58, .35); rise(2, 4, .16); rise(39, 42, .22)
out[-int(.4*S):] *= np.linspace(1, 0, int(.4*S))[:, None]
w = os.path.join(HERE, "music.wav"); sf.write(w, out/np.abs(out).max()*.85, S, subtype="PCM_24")
r = subprocess.run(["ffmpeg", "-hide_banner", "-i", w, "-af", "loudnorm=I=-14:TP=-1.5:LRA=11:print_format=summary", "-f", "null", "-"], capture_output=True, text=True).stderr
g = -14-float(next(l for l in r.splitlines() if "Input Integrated" in l).split()[2])
subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", w, "-af", f"volume={g}dB,alimiter=limit=0.84:level=false", "-b:a", "256k", os.path.join(HERE, "music.mp3")], check=True); os.remove(w); print("gain", round(g, 1), "dB, saved music.mp3")
