"""The arm for many starts at once, and the scoring rules from matlab/run_case.m and run_metrics.m.

simulate(..., plant="matlab") uses the equations and Runge-Kutta step from the MATLAB code.
simulate(..., plant="mujoco") uses mujoco/pendubot.xml. Both step at 1 ms.
"""
import mujoco
import numpy as np

from pendubot_env import HOLD, TAU_MAX, XML, observe, wrap

# Same numbers as matlab/params.m. ASSUMED solid-bar masses and friction.
_in = 0.0254
L = 11*_in
M = 2700*L*(2*_in)*(0.25*_in)
R = L/2
I = M*L**2/12
G = 9.81
B1, B2 = 0.002, 0.0014
A, D, H = I + M*R**2 + M*L**2, I + M*R**2, M*L*R
P, S = (M*R + M*L)*G, M*R*G


def dynamics(x, tau, d2=0.0):
    """Rows of states in, rows of state derivatives out. d2 is a torque on joint 2."""
    q1, q2, v1, v2 = x.T
    s2, c2, s12 = np.sin(q2), np.cos(q2), np.sin(q1 + q2)
    m11, m12 = A + D + 2*H*c2, D + H*c2
    w1 = tau + H*s2*(2*v1*v2 + v2**2) + P*np.sin(q1) + S*s12 - B1*v1
    w2 = d2 - H*s2*v1**2 + S*s12 - B2*v2
    det = m11*D - m12**2
    return np.stack([v1, v2, (D*w1 - m12*w2)/det, (m11*w2 - m12*w1)/det], axis=1)


def rk4(x, tau, d2, h=0.001):
    k1 = dynamics(x, tau, d2)
    k2 = dynamics(x + h/2*k1, tau, d2)
    k3 = dynamics(x + h/2*k2, tau, d2)
    k4 = dynamics(x + h*k3, tau, d2)
    return x + h/6*(k1 + 2*k2 + 2*k3 + k4)


class Policy:
    """The trained network: plain matrix lines, no learning library needed."""

    def __init__(self, path):
        f = np.load(path)
        self.layers = [(f[f"W{i}"], f[f"b{i}"]) for i in range(1, len(f.files)//2 + 1)]

    def __call__(self, x):
        y = observe(x)
        for W, b in self.layers[:-1]:
            y = np.maximum(0, y @ W.T + b)
        W, b = self.layers[-1]
        return TAU_MAX*np.tanh(y @ W.T + b)[..., 0]


def simulate(policy, x0, seconds, push=0.0, cut_at_90=False, plant="matlab"):
    """x0 is n-by-4. Returns states (n, N+1, 4) and torques (n, N).

    push: torque on joint 2 from 1.0 to 1.1 s. cut_at_90: the motor stays off for good
    once link 1 passes 90 deg, the balance-only rule in run_case.m.
    """
    x = np.array(x0, dtype=float)
    n, N = len(x), round(seconds/0.001)
    X, T = np.zeros((n, N + 1, 4)), np.zeros((n, N))
    X[:, 0] = x
    fallen = np.zeros(n, dtype=bool)
    if plant == "mujoco":
        model = mujoco.MjModel.from_xml_path(str(XML))
        datas = [mujoco.MjData(model) for _ in range(n)]
        for d, s in zip(datas, x):
            d.qpos[:], d.qvel[:] = s[:2], s[2:]
    for k in range(N):
        if k % HOLD == 0:
            command = policy(x)
        if cut_at_90:
            fallen |= np.cos(x[:, 0]) < 0
        tau = np.where(fallen, 0.0, command)
        d2 = push if 1000 <= k < 1100 else 0.0
        if plant == "matlab":
            x = rk4(x, tau, d2)
        else:
            for i, d in enumerate(datas):
                d.ctrl[0], d.qfrc_applied[1] = tau[i], d2
                mujoco.mj_step(model, d)
                x[i, :2], x[i, 2:] = d.qpos, d.qvel
        X[:, k + 1], T[:, k] = x, tau
    return X, T


def settle_times(X, band_deg=2.0):
    """Time from which both links stay within the band, NaN if they never do."""
    worst = np.abs(wrap(X[:, :, :2])).max(axis=2)
    out = np.full(len(X), np.nan)
    for i, w in enumerate(worst):
        bad = np.flatnonzero(w > np.deg2rad(band_deg))
        if len(bad) == 0:
            out[i] = 0
        elif bad[-1] < len(w) - 1:
            out[i] = (bad[-1] + 1)*0.001
    return out


def test_starts():
    """The 100 starts near upright and 50 near hanging from matlab/compare_controllers.m."""
    g = 1.1673039782614187
    def spread(n, size):
        i = np.arange(1, n + 1)[:, None]
        return np.array(size)*(2*np.mod(0.5 + i*g**-np.arange(1.0, 5.0), 1) - 1)
    near = spread(100, [np.pi/6, np.pi/6, 1, 1])
    hang = spread(50, [0.3, 0.3, 1, 1]) + [np.pi, 0, 0, 0]
    return near, hang
