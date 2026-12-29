import ctypes
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent

lib = ctypes.CDLL(str(ROOT / "libpendubot.so"))


# Match the C pendubot_state structure exactly
class PendubotState(ctypes.Structure):
    _fields_ = [
        ("kind", ctypes.c_int),
        ("mode", ctypes.c_int),
        ("integral", ctypes.c_double),
        ("plan", ctypes.c_double * 8),
        ("countdown", ctypes.c_int),
    ]


# Define C function signatures
lib.pendubot_init.argtypes = [
    ctypes.POINTER(PendubotState),
    ctypes.c_int,
]
lib.pendubot_init.restype = None

lib.pendubot_step.argtypes = [
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(PendubotState),
]
lib.pendubot_step.restype = ctypes.c_double


model = mujoco.MjModel.from_xml_path(
    str(ROOT / "pendubot.xml")
)

DT = model.opt.timestep
T = 10.0
N = round(T / DT)

CONTROLLERS = {
    "LQR": 0,
    "PID": 1,
    "Fuzzy": 2,
    "NMPC": 3,
}

REFERENCE = {
    "LQR": 2.27,
    "PID": 5.32,
    "Fuzzy": 1.88,
    "NMPC": 1.41,
}


def wrap_angles(q):
    return np.arctan2(np.sin(q), np.cos(q))


def settling_time(angles):
    within = np.all(
        np.abs(angles) <= np.deg2rad(2),
        axis=1
    )

    outside = np.flatnonzero(~within)

    if len(outside) == 0:
        return 0.0

    if outside[-1] == len(angles) - 1:
        return np.inf

    return (outside[-1] + 1) * DT


def run_controller(kind):
    data = mujoco.MjData(model)
    state = PendubotState()

    lib.pendubot_init(ctypes.byref(state), kind)

    # Start hanging downward
    data.qpos[:] = [np.pi, 0]
    data.qvel[:] = 0

    mujoco.mj_forward(model, data)

    angles = np.zeros((N + 1, 2))
    torques = np.zeros(N)
    modes = np.zeros(N, dtype=int)

    angles[0] = wrap_angles(data.qpos)

    for k in range(N):

        # Read the current physical state
        x = (ctypes.c_double * 4)(
            *data.qpos,
            *data.qvel
        )

        # Calculate torque using the C controller
        tau = lib.pendubot_step(
            x,
            ctypes.byref(state)
        )

        # Apply torque to the MuJoCo model
        data.ctrl[0] = tau

        torques[k] = tau
        modes[k] = state.mode

        # Advance physics by 1 ms
        mujoco.mj_step(model, data)

        angles[k + 1] = wrap_angles(data.qpos)

    return angles, torques, modes



if __name__ == "__main__":
    print("\n=== MuJoCo C Controller Swing-Up Tests ===")

    passed = 0

    for name, kind in CONTROLLERS.items():

        angles, torques, modes = run_controller(kind)

        settle = settling_time(angles)
        error = abs(settle - REFERENCE[name])

        success = (
            error <= 0.05
            and modes[-1] == 1
            and np.all(np.isfinite(angles))
            and np.all(np.isfinite(torques))
            and np.max(np.abs(torques)) <= 3.0 + 1e-9
        )

        passed += int(success)

        print(f"\n--- {name} ---")
        print(f"Settling time: {settle:.3f} s")
        print(f"MATLAB reference: {REFERENCE[name]:.3f} s")
        print(f"Difference: {error:.3f} s")
        print(f"Final angles: {np.rad2deg(angles[-1])}")
        print(f"Peak torque: {np.max(np.abs(torques)):.4f} Nm")
        print(f"RMS torque: {np.sqrt(np.mean(torques**2)):.4f} Nm")
        print(f"Final mode: {modes[-1]}")
        print("PASS" if success else "FAIL")

    print(f"\nTotal passed: {passed}/4")

    if passed < len(CONTROLLERS):
        raise SystemExit(1)
