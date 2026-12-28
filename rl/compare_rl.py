"""Section 14.3 in Python: every trained network on the standard tests and the 150 test starts.

    python rl/compare_rl.py            # MuJoCo and the MATLAB equations

Same starts, run lengths, 2 deg band and success rule (hold for the last 0.5 s) as
matlab/compare_controllers.m. Writes rl/results_python.csv.
The official numbers come from compare_rl.m in MATLAB.
"""
import csv
import sys
from pathlib import Path

import numpy as np

import plant

HERE = Path(__file__).resolve().parent
TESTS = [("5 deg start", [np.deg2rad(5), 0, 0, 0], 5, 0.0),
         ("Pulse", [0, 0, 0, 0], 5, 0.05),
         ("Swing-up", [np.pi, 0, 0, 0], 10, 0.0)]


def score(policy, which):
    rows = []
    for name, x0, T, push in TESTS:
        swing = name == "Swing-up"
        X, u = plant.simulate(policy, [x0], T, push, cut_at_90=not swing, plant=which)
        ang = np.rad2deg(np.abs(plant.wrap(X[0, :, :2])))
        t = plant.settle_times(X)[0] - (1.1 if push else 0)
        rows.append([name, int(t == t), 1, max(t, 0), np.nan, ang[-1001:].max(1).mean(),
                     np.abs(u).max(), np.sqrt((u**2).mean())])
    near, hang = plant.test_starts()
    for name, x0, T in (("Starts near upright", near, 5), ("Starts near hanging", hang, 10)):
        X, u = plant.simulate(policy, x0, T, cut_at_90=T == 5, plant=which)
        t = plant.settle_times(X)
        ok = t <= T - 0.5
        err = np.rad2deg(np.abs(plant.wrap(X[:, -1001:, :2]))).max(2).mean(1)
        some = ok.any()
        rows.append([name, int(ok.sum()), len(ok), np.median(t[ok]) if some else np.nan,
                     t[ok].max() if some else np.nan, np.median(err[ok]) if some else np.nan,
                     np.abs(u).max(), np.median(np.sqrt((u[ok]**2).mean(1))) if some else np.nan])
    return rows


if __name__ == "__main__":
    pattern = sys.argv[1] if len(sys.argv) > 1 else "*"
    with open(HERE / "results_python.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["network", "arm", "test", "balanced", "starts", "time_to_2deg_s", "slowest_s",
                    "steady_error_deg", "peak_torque_Nm", "rms_torque_Nm"])
        for p in sorted((HERE / "runs").glob(f"{pattern}/policy.npz")):
            for which in ("mujoco", "matlab"):
                print(f"\n{p.parent.name}, {'MuJoCo' if which == 'mujoco' else 'MATLAB equations'}")
                for r in score(plant.Policy(p), which):
                    w.writerow([p.parent.name, which, r[0]] + [f"{v:.4g}" for v in r[1:]])
                    print(f"  {r[0]:20s} {r[1]:3d}/{r[2]:<3d}  {r[3]:6.2f} s  slowest {r[4]:6.2f}  "
                          f"error {r[5]:.3f} deg  peak {r[6]:.2f}  RMS {r[7]:.3f}")
