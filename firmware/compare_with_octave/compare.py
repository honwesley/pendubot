"""Draft: compare the C torques with refN.bin. Run make_reference.m and the two gcc lines in ../README.md first."""
import subprocess
import numpy as np

for k, name in enumerate(["LQR", "PID", "Fuzzy", "NMPC"], 1):
    ref = np.fromfile(f"ref{k}.bin").reshape(-1, 2)
    for build in ("double", "float"):
        subprocess.run([f"../host/pendubot_{build}", "replay", f"in{k}.bin", "out.bin"], check=True)
        out = np.fromfile("out.bin").reshape(-1, 2)
        err = abs(out[:, 0] - ref[:, 0])
        print(f"{name:6} {build:6} {len(out)} states, largest torque difference {err.max():.2g} N*m, "
              f"modes that differ: {(out[:, 1] != ref[:, 1]).sum()}")
