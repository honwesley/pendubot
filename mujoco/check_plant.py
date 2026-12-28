from pathlib import Path

import mujoco
import numpy as np

# State convention:
# q1: absolute angle from vertically UP.
# q2: relative angle to link 1.
# x = [q1, q2, q1dot, q2dot].

root = Path(__file__).resolve().parent

model = mujoco.MjModel.from_xml_path(
    str(root / "pendubot.xml")
)

data = mujoco.MjData(model)

# Load MATLAB reference data.
reference = np.loadtxt(
    root / "reference" / "accelerations.csv",
    delimiter=","
)

absolute_errors = []
relative_errors = []

for row in reference:

    # Extract MATLAB reference values.
    q = row[0:2]
    qd = row[2:4]
    tau = row[4]
    qdd_matlab = row[5:7]

    # Reset MuJoCo state.
    mujoco.mj_resetData(model, data)

    # Apply identical state and torque.
    data.qpos[:] = q
    data.qvel[:] = qd
    data.ctrl[0] = tau

    # Calculate dynamics without advancing time.
    mujoco.mj_forward(model, data)

    qdd_mujoco = data.qacc.copy()

    # Calculate acceleration errors.
    absolute_error = np.linalg.norm(
        qdd_mujoco - qdd_matlab
    )

    relative_error = absolute_error / max(
        np.linalg.norm(qdd_matlab), 1e-12
    )

    absolute_errors.append(absolute_error)
    relative_errors.append(relative_error)

absolute_errors = np.array(absolute_errors)
relative_errors = np.array(relative_errors)

tolerance = 1e-6
passed = relative_errors <= tolerance

print("\n=== MATLAB vs MuJoCo Plant Validation ===")
print(f"Test cases: {len(reference)}")
print(f"Maximum absolute error: {absolute_errors.max():.8e}")
print(f"Mean absolute error: {absolute_errors.mean():.8e}")
print(f"Maximum relative error: {relative_errors.max():.8e}")
print(f"Mean relative error: {relative_errors.mean():.8e}")
print(f"Passed: {passed.sum()}/{len(reference)}")

if np.all(passed):
    print("PASS: MuJoCo matches MATLAB dynamics.")
else:
    print("FAIL: Acceleration mismatch detected.")
    print(f"Worst case index: {relative_errors.argmax()}")
    raise SystemExit(1)

# Free-fall trajectory validation.

reference_fall = np.loadtxt(
    root / "reference" / "free_fall.csv",
    delimiter=","
)

mujoco.mj_resetData(model, data)

data.qpos[:] = [0.3, 0.2]
data.qvel[:] = [0, 0]
data.ctrl[:] = 0

mujoco.mj_forward(model, data)

trajectory = np.zeros((len(reference_fall), 5))

trajectory[0] = [
    data.time,
    *data.qpos,
    *data.qvel
]

for k in range(1, len(reference_fall)):

    mujoco.mj_step(model, data)

    trajectory[k] = [
        data.time,
        *data.qpos,
        *data.qvel
    ]

# Compare all four state variables.
errors = np.abs(
    trajectory[:, 1:] - reference_fall[:, 1:]
)

max_error = np.max(errors)
final_error = np.max(errors[-1])

print("\n=== Free-Fall Validation ===")
print(f"Simulation duration: {data.time:.3f} s")
print(f"Trajectory samples: {len(trajectory)}")

print("Final MATLAB state:")
print(reference_fall[-1, 1:])

print("Final MuJoCo state:")
print(trajectory[-1, 1:])

print(f"Maximum trajectory error: {max_error:.8e}")
print(f"Maximum final state error: {final_error:.8e}")

if final_error <= 1e-5:
    print("PASS: Free-fall final states match.")
else:
    print("FAIL: Free-fall trajectory mismatch.")
    raise SystemExit(1)