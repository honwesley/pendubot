"""Training curves from rl/runs/*/log.csv, saved as results/rl_training.png."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
colors = ["#0072BD", "#D95319", "#7E2F8E"]
fig, axes = plt.subplots(2, 2, figsize=(10, 6.4), sharex="col")
for col, (task, title) in enumerate((("swingup", "One network, swing-up and balance"),
                                     ("balance", "Balance only"))):
    for seed in (1, 2, 3):
        f = here / "runs" / f"{task}_seed{seed}" / "log.csv"
        d = np.genfromtxt(f, delimiter=",", names=True)
        total = 60 if task == "swingup" else 40
        x = d["steps"]/1000
        ok = 100*(d["near_ok_of_40"] + d["hang_ok_of_20"])/total
        axes[0, col].plot(x, ok, color=colors[seed - 1], lw=1.6, label=f"Seed {seed}")
        axes[1, col].plot(x, d["steady_error_deg"], color=colors[seed - 1], lw=1.6)
        last = np.flatnonzero(d["kept"])[-1]        # the network that was kept
        axes[0, col].plot(x[last], ok[last], "o", color=colors[seed - 1], ms=7)
        axes[1, col].plot(x[last], d["steady_error_deg"][last], "o", color=colors[seed - 1], ms=7)
    axes[0, col].set(title=title, ylabel="Validation starts balanced [%]", ylim=(-4, 106))
    axes[1, col].set(xlabel="Training steps of 10 ms [thousands]",
                     ylabel="Steady error, runs that worked [deg]", ylim=(0, 2))
    axes[0, col].legend(loc="lower right", frameon=False)
for ax in axes.flat:
    ax.grid(alpha=0.3)
    ax.spines[["top", "right"]].set_visible(False)
fig.text(0.5, 0.005, "Dots mark the network that was kept. Simulation with assumed masses, friction and torque limit.",
         ha="center", fontsize=9)
fig.tight_layout(rect=(0, 0.03, 1, 1))
fig.savefig(here.parent / "results" / "rl_training.png", dpi=150)
