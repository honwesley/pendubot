import ctypes

import mujoco
import numpy as np

from run_controllers import (
    lib,
    PendubotState,
    model,
    DT,
    CONTROLLERS,
    wrap_angles,
    settling_time,
)

T = 5.0
N = round(T / DT)

PUSH_START = 1.0
PUSH_END = 1.1
PUSH_TORQUE = 0.05

REFERENCE = {
    "LQR": 0.75,
    "PID": 2.04,
    "Fuzzy": 0.77,
    "NMPC": 0.75,
}


def run_disturbance(kind):
    data = mujoco.MjData(model)
    state = PendubotState()

    lib.pendubot_init(ctypes.byref(state), kind)

    # Start upright and stationary
    data.qpos[:] = [0, 0]
    data.qvel[:] = [0, 0]

    mujoco.mj_forward(model, data)

    angles = np.zeros((N + 1, 2))
    torques = np.zeros(N)
    modes = np.zeros(N, dtype=int)

    for k in range(N):

        t = k * DT

        x = (ctypes.c_double * 4)(
            *data.qpos,
            *data.qvel
        )

        tau = lib.pendubot_step(
            x,
            ctypes.byref(state)
        )

        data.ctrl[0] = tau

        # Apply external torque to passive joint
        data.qfrc_applied[:] = 0

        if PUSH_START <= t < PUSH_END:
            data.qfrc_applied[1] = PUSH_TORQUE

        torques[k] = tau
        modes[k] = state.mode

        mujoco.mj_step(model, data)

        angles[k + 1] = wrap_angles(data.qpos)

    return angles, torques, modes


print("\n=== MuJoCo Disturbance Recovery ===")

passed = 0

for name, kind in CONTROLLERS.items():

    angles, torques, modes = run_disturbance(kind)

    push_index = round(PUSH_END / DT)

    recovery = settling_time(
        angles[push_index:]
    )

    error = abs(recovery - REFERENCE[name])

    success = (
        error <= 0.05
        and modes[-1] == 1
        and np.all(np.isfinite(angles))
        and np.all(np.isfinite(torques))
        and np.max(np.abs(torques)) <= 3.0 + 1e-9
    )

    passed += int(success)

    print(f"\n--- {name} ---")
    print(f"Recovery time: {recovery:.3f} s")
    print(f"MATLAB reference: {REFERENCE[name]:.3f} s")
    print(f"Difference: {error:.3f} s")
    print(f"Peak angles (deg): "
          f"{np.rad2deg(np.max(np.abs(angles), axis=0))}")
    print(f"Final angles (deg): {np.rad2deg(angles[-1])}")
    print(f"Peak motor torque: {np.max(np.abs(torques)):.4f} Nm")
    print(f"Final mode: {modes[-1]}")
    print("PASS" if success else "FAIL")

print(f"\nTotal passed: {passed}/4")

if passed < len(CONTROLLERS):
    raise SystemExit(1)
