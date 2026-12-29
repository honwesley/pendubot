"""Shot 11: save the MuJoCo swing-up to motion/mujoco.csv. Same run as mujoco/run_controllers.py.

    pip install mujoco numpy
    build mujoco/libpendubot.so first, see mujoco/README.md
    python video/mujoco_motion.py

Run again when the C controllers change. q1 from vertically up, q2 relative to link 1, radians, positive toward +x.
"""
import ctypes, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "mujoco"))
import mujoco
from run_controllers import CONTROLLERS, DT, PendubotState, lib, model, settling_time, wrap_angles
rows, head = None, "t"
for name, kind in CONTROLLERS.items():
    d, s = mujoco.MjData(model), PendubotState(); lib.pendubot_init(ctypes.byref(s), kind)
    d.qpos[:] = [np.pi, 0]; mujoco.mj_forward(model, d); q = [d.qpos.copy()]
    for _ in range(round(10/DT)):
        d.ctrl[0] = lib.pendubot_step((ctypes.c_double*4)(*d.qpos, *d.qvel), ctypes.byref(s)); mujoco.mj_step(model, d); q.append(d.qpos.copy())
    q = np.array(q); print(name, "upright from", round(settling_time(wrap_angles(q)), 2), "s")
    if rows is None: rows = [np.arange(len(q))[::17]*DT]
    rows += [q[::17, 0], q[::17, 1]]; head += f",{name.lower()}_q1,{name.lower()}_q2"
os.makedirs(os.path.join(HERE, "motion"), exist_ok=True)
np.savetxt(os.path.join(HERE, "motion", "mujoco.csv"), np.array(rows).T, fmt=["%.3f"]+["%.4f"]*8, delimiter=",", header=head, comments="")
