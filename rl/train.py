"""Train one network with SAC in MuJoCo (section 14.2).

    python rl/train.py balance 1      # task, seed
    python rl/train.py swingup 1

Writes rl/runs/<task>_seed<seed>/: policy.npz (network), log.csv (training curve), settings.json.
Every CHECK_EVERY steps the network runs without exploration noise from fixed validation
starts. The network with the best validation score is kept. The validation starts are random
and are not the 150 test starts.
"""
import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv

import plant
from pendubot_env import PendubotEnv, HOLD

STEPS = {"balance": 250_000, "swingup": 400_000}
CHECK_EVERY = 10_000
N_ENVS = 4
FIRST_RATE, LAST_RATE = 7e-4, 5e-5
SETTINGS = dict(gamma=0.99, batch_size=256, buffer_size=400_000, learning_starts=5_000,
                tau=0.005, train_freq=1, gradient_steps=2, ent_coef="auto_0.1",
                policy_kwargs=dict(net_arch=dict(pi=[64, 64], qf=[256, 256])))


def validation_starts():
    r = np.random.default_rng(20261228)
    near = r.uniform(-1, 1, (40, 4))*[np.pi/6, np.pi/6, 1, 1]
    hang = r.uniform(-1, 1, (20, 4))*[0.3, 0.3, 1, 1] + [np.pi, 0, 0, 0]
    return near, hang


def save_policy(model, path):
    s = model.policy.actor.state_dict()
    names = ["latent_pi.0", "latent_pi.2", "mu"]
    np.savez(path, **{f"{k}{i}": s[f"{n}.{w}"].cpu().numpy().astype(float)
                      for i, n in enumerate(names, 1) for k, w in (("W", "weight"), ("b", "bias"))})


class Validate(BaseCallback):
    def __init__(self, task, out):
        super().__init__()
        self.task, self.out, self.best, self.next = task, out, (-1, -np.inf), CHECK_EVERY
        self.near, self.hang = validation_starts()
        self.began = time.time()
        self.file = open(out / "log.csv", "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow(["steps", "minutes", "near_ok_of_40", "hang_ok_of_20", "median_near_s",
                           "median_hang_s", "steady_error_deg", "kept"])

    def _on_step(self):
        if self.num_timesteps < self.next:
            return True
        self.next += CHECK_EVERY
        save_policy(self.model, self.out / "latest.npz")
        policy = plant.Policy(self.out / "latest.npz")
        ok, median, errors = [], [], []
        for starts, use in ((self.near, True), (self.hang, self.task == "swingup")):
            if not use:
                ok.append(0), median.append(np.nan)
                continue
            X, _ = plant.simulate(policy, starts, 5, cut_at_90=starts is self.near, plant="mujoco")
            s = plant.settle_times(X)
            good = s <= 4.5
            ok.append(int(good.sum()))
            median.append(float(np.median(s[good])) if good.any() else np.nan)
            if good.any():
                errors.append(np.rad2deg(np.abs(plant.wrap(X[good, -1000:, :2])).max(2).mean()))
        # most starts balanced, then the lowest sum of median times [s] and steady error [deg]
        score = (sum(ok), -np.nansum(median) - (np.mean(errors) if errors else np.inf))
        keep = score > self.best
        if keep:
            self.best = score
            (self.out / "latest.npz").replace(self.out / "policy.npz")
        self.csv.writerow([self.num_timesteps, f"{(time.time() - self.began)/60:.1f}", *ok,
                           *(f"{m:.3f}" for m in median),
                           f"{np.mean(errors) if errors else np.nan:.3f}", int(keep)])
        self.file.flush()
        return True


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("task", choices=STEPS)
    a.add_argument("seed", type=int)
    a.add_argument("--steps", type=int)
    a = a.parse_args()
    steps = a.steps or STEPS[a.task]
    out = Path(__file__).resolve().parent / "runs" / f"{a.task}_seed{a.seed}"
    out.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    env = DummyVecEnv([lambda: PendubotEnv(a.task)]*N_ENVS)
    model = SAC("MlpPolicy", env, seed=a.seed, device="cpu",
                learning_rate=lambda left: LAST_RATE + (FIRST_RATE - LAST_RATE)*left, **SETTINGS)
    began = time.time()
    model.learn(steps, callback=Validate(a.task, out))
    (out / "latest.npz").unlink(missing_ok=True)
    json.dump(dict(task=a.task, seed=a.seed, steps=steps, n_envs=N_ENVS, hold_ms=HOLD,
                   learning_rate=[FIRST_RATE, LAST_RATE], minutes=round((time.time() - began)/60, 1),
                   **SETTINGS), open(out / "settings.json", "w"), indent=1)
