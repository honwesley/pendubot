"""Section 13.4: record results/mujoco_swingup.mp4.

All four controllers swing the arm up, balance it, then take a push on link 2.
Needs the C library, see README.md in this folder.

q1: absolute angle from vertically UP. q2: angle relative to link 1.
Positive turns toward +x. x = [q1, q2, q1dot, q2dot].

The masses, friction and 3 N*m limit are assumptions, same as params.m.
The controllers are the draft C code in firmware/.
"""
import ctypes

import imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from run_controllers import (
    lib, PendubotState, model, DT, CONTROLLERS, REFERENCE, ROOT,
    wrap_angles, settling_time,
)

T = 11.5                             # length of the video [s]
PUSH_START, PUSH_END = 8.0, 8.1      # [s]
PUSH_TORQUE = 0.05                   # on joint 2 [N*m], same size as check_disturbance.py
FPS = 30
W, H = 1280, 720
PANEL_W, PANEL_H, TOP = W // 4, 400, 150


def simulate(kind):
    """One continuous run: hanging start, swing-up, balance, push."""
    n = round(T / DT)
    data = mujoco.MjData(model)
    state = PendubotState()
    lib.pendubot_init(ctypes.byref(state), kind)
    data.qpos[:] = [np.pi, 0]
    q = np.zeros((n + 1, 2))
    q[0] = data.qpos
    tau = np.zeros(n + 1)
    first, last = round(PUSH_START / DT), round(PUSH_END / DT)
    for k in range(n):
        x = (ctypes.c_double * 4)(*data.qpos, *data.qvel)
        tau[k] = data.ctrl[0] = lib.pendubot_step(x, ctypes.byref(state))
        data.qfrc_applied[1] = PUSH_TORQUE if first <= k < last else 0
        mujoco.mj_step(model, data)
        q[k + 1] = data.qpos
    tau[n] = tau[n - 1]
    return q, tau


def model_for_drawing():
    """The same arm with a light background and a shoulder mount. Only used for the pictures."""
    spec = mujoco.MjSpec.from_file(str(ROOT / "pendubot.xml"))
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=[.95, .96, .97], rgb2=[.95, .96, .97], width=64, height=64)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, .03, 0],
                            size=[.035, .02, .035], rgba=[.25, .25, .28, 1])
    m = spec.compile()
    # Zoom the front camera so the whole circle fits in a narrow panel.
    half_width = 1.08 * 2 * 0.2794
    m.cam_fovy[0] = 2 * np.degrees(np.arctan(half_width * PANEL_H / PANEL_W / 1.7))
    return m


runs = {}
ok = True
for name, kind in CONTROLLERS.items():
    q, tau = simulate(kind)
    ang = wrap_angles(q)
    settle = settling_time(ang[:round(PUSH_START / DT) + 1])
    recovery = settling_time(ang[round(PUSH_END / DT):])
    good = abs(settle - REFERENCE[name]) <= 0.05 and np.isfinite(recovery)
    ok = ok and good
    print(f"{'PASS' if good else 'FAIL'}  {name:5s} within 2 deg from {settle:.2f} s "
          f"(MATLAB {REFERENCE[name]:.2f} s), {recovery:.2f} s after the push")
    runs[name] = (q, tau, np.max(np.abs(np.degrees(ang)), axis=1))
if not ok:
    raise SystemExit("No video saved, because the runs don't match.")

big, mid, small = (ImageFont.load_default(size=s) for s in (30, 24, 18))
draw_model = model_for_drawing()
draw_data = mujoco.MjData(draw_model)
renderer = mujoco.Renderer(draw_model, PANEL_H, PANEL_W)
out = ROOT.parent / "results" / "mujoco_swingup.mp4"

with imageio.get_writer(out, fps=FPS, codec="libx264", quality=8, macro_block_size=16) as video:
    for i in range(int(T * FPS) + 1):
        k = round(i / FPS / DT)
        t = k * DT
        frame = Image.new("RGB", (W, H), "white")
        d = ImageDraw.Draw(frame)
        d.text((W / 2, 36), "Pendubot in MuJoCo", font=big, fill="black", anchor="mm")
        d.text((W / 2 - 60, 78), f"t = {t:.2f} s", font=mid, fill="black", anchor="lm")
        if PUSH_START <= t <= PUSH_START + 0.6:
            d.text((W / 2 + 90, 78), "Push on link 2", font=mid, fill=(190, 50, 20), anchor="lm")
        for j, (name, (q, tau, worst)) in enumerate(runs.items()):
            draw_data.qpos[:] = q[k]
            mujoco.mj_forward(draw_model, draw_data)
            renderer.update_scene(draw_data, camera="front")
            frame.paste(Image.fromarray(renderer.render()), (j * PANEL_W, TOP))
            mx = (j + 0.5) * PANEL_W
            d.text((mx, TOP - 24), name, font=mid, fill="black", anchor="mm")
            y = TOP + PANEL_H
            torque = round(tau[k], 2) + 0.0          # + 0.0 turns -0.00 into 0.00
            d.text((mx, y + 24), f"Torque {torque:+.2f} N·m", font=small, fill="black", anchor="mm")
            if worst[k] <= 2:
                d.text((mx, y + 52), "Within 2 deg", font=small, fill=(0, 120, 60), anchor="mm")
        d.text((W / 2, H - 50), "Simulation. Masses, friction and the 3 N·m limit are assumed.",
               font=small, fill=(70, 70, 70), anchor="mm")
        d.text((W / 2, H - 24), "Controllers: draft C code. Playback in real time.",
               font=small, fill=(70, 70, 70), anchor="mm")
        video.append_data(np.asarray(frame))
print(f"Saved {out}")
