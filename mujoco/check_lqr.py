from pathlib import Path

import mujoco
import numpy as np

# Convention:
# q1: absolute angle from vertically UP.
# q2: relative angle to link 1.
# x = [q1, q2, q1dot, q2dot].

root = Path(__file__).resolve().parent

model = mujoco.MjModel.from_xml_path(
    str(root / "pendubot.xml")
)

data = mujoco.MjData(model)

# Load LQR gain calculated in MATLAB.
K = np.loadtxt(
    root / "reference" / "lqr_gain.csv",
    delimiter=","
).reshape(4)

# Start 5 degrees away from upright.
data.qpos[:] = [np.deg2rad(5), 0]
data.qvel[:] = 0

mujoco.mj_forward(model, data)

h = model.opt.timestep
T = 4
N = round(T / h)

states = np.zeros((N + 1, 4))
torques = np.zeros(N)
times = np.arange(N + 1) * h

states[0] = np.concatenate(
    (data.qpos, data.qvel)
)

for k in range(N):

    # Read the current state.
    x = np.concatenate(
        (data.qpos, data.qvel)
    )

    # Wrap both angles to [-pi, pi].
    z = x.copy()

    z[:2] = np.arctan2(
        np.sin(z[:2]),
        np.cos(z[:2])
    )

    # Calculate LQR control torque.
    tau = -K @ z

    # Enforce motor torque limit.
    tau = np.clip(tau, -3, 3)

    # Apply torque.
    data.ctrl[0] = tau

    torques[k] = tau

    # Advance physics by one millisecond.
    mujoco.mj_step(model, data)

    states[k + 1] = np.concatenate(
        (data.qpos, data.qvel)
    )

# Calculate settling time.
angles = np.arctan2(
    np.sin(states[:, :2]),
    np.cos(states[:, :2])
)

inside = np.all(
    np.abs(angles) <= np.deg2rad(2),
    axis=1
)

outside = np.flatnonzero(~inside)

if len(outside) == 0:
    settling_time = 0.0
elif outside[-1] == N:
    settling_time = np.nan
else:
    settling_time = times[outside[-1] + 1]

print("\n=== MuJoCo LQR Balance Test ===")

print("LQR gain:", K)

print(f"Settling time: {settling_time:.3f} s")

print("Final angles (deg):",
      np.rad2deg(angles[-1]))

print(f"Peak torque: {np.max(np.abs(torques)):.4f} Nm")

print(f"RMS torque: {np.sqrt(np.mean(torques**2)):.4f} Nm")

if abs(settling_time - 0.87) <= 0.05:
    print("PASS: LQR matches MATLAB settling time.")
else:
    print("FAIL: LQR settling time mismatch.")
    raise SystemExit(1)