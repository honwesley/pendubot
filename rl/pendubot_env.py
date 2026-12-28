"""Gymnasium environment around mujoco/pendubot.xml (section 14.1).

Convention, same as the MATLAB code: q1 absolute from vertically UP, q2 RELATIVE to
link 1, positive toward +x, x = [q1, q2, q1dot, q2dot]. Upright is zeros, hanging is q1 = pi.

Masses, friction and the 3 N*m limit come from pendubot.xml and are assumed values.

One action is held for 10 ms, which is 10 MuJoCo steps of 1 ms.
"""
from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np

XML = Path(__file__).resolve().parent.parent / "mujoco" / "pendubot.xml"

TAU_MAX = 3.0            # N*m, same limit as every other controller
HOLD = 10                # MuJoCo steps per action
SPEED_SCALE = (10.0, 20.0)   # rad/s, scales the two speeds the network sees
SPEED_LIMIT = (40.0, 80.0)   # rad/s, a training run ends past this


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def observe(x):
    """What the network sees, from the state. Works on one state or on rows of states."""
    x = np.asarray(x, dtype=float)
    q1, q2, d1, d2 = x[..., 0], x[..., 1], x[..., 2], x[..., 3]
    return np.stack([np.sin(q1), np.cos(q1), np.sin(q2), np.cos(q2),
                     d1 / SPEED_SCALE[0], d2 / SPEED_SCALE[1]], axis=-1)


def reward(x, action):
    """0 to 1 per step, minus a small torque penalty.

    d      = |[q1, q2, 0.1*q1dot, 0.1*q2dot]|, distance from resting upright
    height = (cos(q1) + cos(q1 + q2))/2, from -1 hanging to 1 upright
    reward = 0.3*(1 + height)/2 + 0.3*exp(-(d/0.5)^2) + 0.4*exp(-d/0.05) - 0.01*action^2
    """
    q1, q2 = wrap(x[0]), wrap(x[1])
    d = np.sqrt(q1**2 + q2**2 + (0.1*x[2])**2 + (0.1*x[3])**2)
    height = (np.cos(q1) + np.cos(q1 + q2))/2
    return float(0.3*(1 + height)/2 + 0.3*np.exp(-(d/0.5)**2)
                 + 0.4*np.exp(-d/0.05) - 0.01*action**2)


class PendubotEnv(gym.Env):
    """task "balance": random starts near upright, ends when link 1 passes 90 deg.
    task "swingup": random starts near hanging, near upright and anywhere, one network does all.
    """
    metadata = {"render_modes": []}

    def __init__(self, task="swingup", max_angle_deg=30.0, seconds=5.0):
        self.task = task
        self.max_angle = np.deg2rad(max_angle_deg)
        self.max_steps = round(seconds/0.001/HOLD)
        self.model = mujoco.MjModel.from_xml_path(str(XML))
        self.data = mujoco.MjData(self.model)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (6,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (1,), np.float32)
        self.steps = 0

    def _start(self):
        r = self.np_random
        near = np.concatenate([r.uniform(-self.max_angle, self.max_angle, 2), r.uniform(-1, 1, 2)])
        if self.task == "balance":
            return near
        pick = r.random()
        if pick < 0.5:                                      # near hanging, wider than the test
            return np.array([np.pi, 0, 0, 0]) + r.uniform(-1, 1, 4)*[0.4, 0.4, 1.2, 1.2]
        if pick < 0.8:
            return near
        return r.uniform(-1, 1, 4)*[np.pi, np.pi, 5, 8]     # anywhere

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        x = self._start() if not options else np.asarray(options["x0"], dtype=float)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:], self.data.qvel[:] = x[:2], x[2:]
        mujoco.mj_forward(self.model, self.data)
        self.steps = 0
        return observe(x).astype(np.float32), {}

    def step(self, action):
        a = float(np.clip(np.asarray(action).reshape(-1)[0], -1, 1))
        self.data.ctrl[0] = TAU_MAX*a
        mujoco.mj_step(self.model, self.data, nstep=HOLD)
        x = np.concatenate([self.data.qpos, self.data.qvel])
        self.steps += 1
        ended = abs(x[2]) > SPEED_LIMIT[0] or abs(x[3]) > SPEED_LIMIT[1]
        if self.task == "balance":
            ended = ended or np.cos(x[0]) < 0
        return (observe(x).astype(np.float32), reward(x, a), bool(ended),
                self.steps >= self.max_steps, {})
