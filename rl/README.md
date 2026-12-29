# Reinforcement learning controller

A fifth controller for the Pendubot that learned by trial and error in the MuJoCo model. One small network swings the arm up and balances it. It uses no equations, no LQR and no switching rule.

Simulation only. The masses, friction and 3 N·m torque limit are assumed, as in `matlab/params.m`.

## Compare it in MATLAB

From the `rl` folder, no toolbox needed:

```matlab
compare_rl
```

It runs all three networks on the same standard tests and 150 starts as `compare_controllers.m`, and saves `rl_standard.csv`, `rl_starts.csv`, `rl_comparison.mat` and `rl_comparison.png` in `results/`. It needs `results/comparison.mat` from `compare_controllers` for the figure.

Then the section 8 tests, with the same settings and starts as the other four controllers. The networks are used as trained, so they never saw noise, delay, dry friction, a motor or a different arm:

```matlab
section8_rl(true)     % a few minutes, checks that it runs, saves nothing
section8_rl           % the real run, 11 minutes on a Mac
```

It saves `rl_section8.csv`, `rl_section8.mat`, `rl_section8_log.txt`, `rl_section8.png` and `rl_recovery_map.png` in `results/`. It does not change the section 8 files.

## How it was trained

| Setting | Value |
|---|---|
| Method | SAC (soft actor-critic), from `stable-baselines3` |
| Arm | `mujoco/pendubot.xml`, as it was on 2026-12-28 with no elbow friction. The default is now 0.0014 N·m·s/rad, and the networks are tested on that without retraining |
| What it sees | sin and cos of both angles, `q1dot/10`, `q2dot/20` |
| What it does | One number from -1 to 1, times 3 N·m |
| Control step | A new torque every 10 ms. LQR, PID and fuzzy update every 1 ms, NMPC solves every 10 ms |
| Network | Two hidden layers of 64, 4673 numbers |
| Swing-up and balance starts | 50% near hanging, 30% near upright (30 deg, 1 rad/s), 20% anywhere |
| Balance-only starts | Near upright (30 deg, 1 rad/s) |
| Length | 400,000 steps for swing-up and balance, 250,000 for balance only |
| Seeds | 1, 2 and 3 for each |
| Time | About 36 minutes per swing-up network and 22 to 24 per balance-only network on a cloud computer, several running at once |

Reward for each step:

```
d      = |[q1, q2, 0.1*q1dot, 0.1*q2dot]|          distance from resting upright
height = (cos(q1) + cos(q1 + q2))/2
reward = 0.3*(1 + height)/2 + 0.3*exp(-(d/0.5)^2) + 0.4*exp(-d/0.05) - 0.01*action^2
```

Every 10,000 steps the network ran from 60 fixed validation starts (40 for balance only), and the best one was kept. The 150 test starts were never used for training or for picking. The random validation and training starts do come from the same ranges as the test starts, which helps the network on this test.

`runs/` has the settings, training curve and network for each seed. `networks/` has the same networks as CSV files for MATLAB. A short trial run came first, to check that the setup worked. After it, the rule for picking the best network was changed to include steady error, and all six networks were trained from scratch.

The balance-only networks were a first step and are not in the MATLAB comparison. Their training was much less steady than the combined one (`results/rl_training.png`), and the kept networks rest 0.01 to 0.9 deg off upright. The combined networks replaced them.

## Run the Python side

From the repo folder:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install mujoco gymnasium stable-baselines3 matplotlib
python rl/compare_rl.py           # test the saved networks in MuJoCo and on the MATLAB equations
python rl/train.py swingup 1      # train again: task (swingup or balance), then seed. Replaces that seed's files
python rl/export_networks.py      # write the CSV files for MATLAB
python rl/plot_training.py        # training curves, results/rl_training.png
```

Used: Python 3.13, MuJoCo 4.2.0, Gymnasium 1.4.0, Stable-Baselines3 2.9.2, PyTorch 2.16.0. Training again on another computer can give slightly different networks.
