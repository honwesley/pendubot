"""Section 18.2, the MuJoCo part: a 10 s swing-up from hanging with every controller.

    pip install mujoco numpy gymnasium      # and a C compiler
    python versions/run_mujoco.py           # from the repo folder
    python versions/run_mujoco.py <folder>  # C code and gains from another folder than firmware/src

Builds the C controllers fresh, so it always uses the current code. Writes
results/versions_mujoco.csv (times) and results/versions_mujoco_angles.csv (angles every 10 ms).
check_versions.m calls this if Python has the packages. Otherwise it reads the saved files.

LQR, PID, fuzzy and NMPC are the C code in double precision. The learned controller is the network in rl/.

Convention: q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x,
x = [q1, q2, q1dot, q2dot]. Upright is zeros, hanging is q1 = pi.
"""
import platform
import re
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SRC = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "firmware" / "src"
# check_versions.m repeats both sums, to see if the saved files are out of date.
INPUTS = [SRC / "pendubot_control.c", SRC / "pendubot_control.h",
          ROOT / "mujoco" / "pendubot.xml"] + [ROOT / "rl" / "networks" / f"swingup_seed{i}.csv" for i in (1, 2, 3)]


def gains_sum():
    """Weighted sum of the numbers in pendubot_gains.h. MATLAB and Octave write them with tiny differences."""
    v = re.findall(r"PB_NUM\(([^)]+)\)", (SRC / "pendubot_gains.h").read_text().split("#define PENDUBOT_GAINS_H")[1])
    return sum((i + 1)*float(a) for i, a in enumerate(v))


def build():
    cc = next((c for c in ("cc", "gcc", "clang") if shutil.which(c)), None)
    if cc is None:
        sys.exit("No C compiler found.")
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-DPB_DOUBLE", f"-I{SRC}", str(SRC / "pendubot_control.c"),
                    "-lm", "-o", str(ROOT / "mujoco" / "libpendubot.so")], check=True)


def main():
    build()
    sys.path[:0] = [str(ROOT / "mujoco"), str(ROOT / "rl")]
    import plant                                  # the learned controller in MuJoCo
    import run_controllers as rc                  # needs the library built above

    names, angles, torques = [], [], []
    for key, kind in (("lqr", 0), ("pid", 1), ("fuzzy", 2), ("nmpc", 3)):
        q, tau, _ = rc.run_controller(kind)
        names.append(key), angles.append(q), torques.append(tau)
    for seed in (1, 2, 3):
        net = plant.Policy(ROOT / "rl" / "runs" / f"swingup_seed{seed}" / "policy.npz")
        X, tau = plant.simulate(net, [[np.pi, 0, 0, 0]], 10, plant="mujoco")
        names.append(f"rl{seed}"), angles.append(plant.wrap(X[0, :, :2])), torques.append(tau[0])

    out = ROOT / "results"
    with open(out / "versions_mujoco.csv", "w") as f:
        f.write("controller,settle_s,final_error_deg,peak_torque_Nm,input_bytes,gains_sum,made_with\n")
        total = sum(sum(p.read_bytes()) for p in INPUTS)
        made = f"MuJoCo {mujoco.__version__} on {platform.system()}"
        for n, q, tau in zip(names, angles, torques):
            f.write(f"{n},{rc.settling_time(q):.3f},{np.rad2deg(abs(q[-1]).max()):.4g},{abs(tau).max():.6g},{total},{gains_sum():.12g},{made}\n")
            print(f"{n:6s} within 2 deg from {rc.settling_time(q):.3f} s")
    head = "t_s," + ",".join(f"{n}_q1,{n}_q2" for n in names)
    t = np.arange(0, 10001, 10)*0.001
    np.savetxt(out / "versions_mujoco_angles.csv", np.column_stack([t] + [q[::10] for q in angles]),
               fmt="%.9g", delimiter=",", header=head, comments="")
    print("Saved results/versions_mujoco.csv and versions_mujoco_angles.csv")


if __name__ == "__main__":
    main()
