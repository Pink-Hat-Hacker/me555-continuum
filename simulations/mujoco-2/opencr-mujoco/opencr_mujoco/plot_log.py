#!/usr/bin/env python3
"""Plot a teleop CSV log from the ST3215 bridge.

    python plot_log.py logs/20261208_150000.csv            # writes the same name with .png

Four panels, one colour per tendon (A red, B green, C yellow, as in the MATLAB plots):
  1. cable length change: commanded by the sim (dashed), sent after payout scaling (thin),
     measured from the servo step count (solid). Gap between sent and measured = tracking lag.
  2. tension: MuJoCo's predicted cable tension (dashed) vs the servo's current-based estimate
     (solid). The servo estimate is only good to ~1-2 N; expect offsets at low force.
  3. motor current (mA) - the jam guard stops winding in above wind_stop_ma (250 mA ~ 15 N).
  4. simulated tip position (mm).
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

COLORS = {"A": "#e65050", "B": "#5ac86e", "C": "#f0be46"}


def main(path):
    d = pd.read_csv(path).iloc[1:]           # first row is before the first sim step
    t = d["t_s"]
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for k, c in COLORS.items():
        ax[0].plot(t, d[f"cmd_mm_{k}"], "--", color=c, lw=1, label=f"{k} sim command")
        ax[0].plot(t, d[f"sent_mm_{k}"], color=c, lw=0.8, alpha=0.6)
        ax[0].plot(t, d[f"meas_mm_{k}"], color=c, lw=2, label=f"{k} measured")
        ax[1].plot(t, d[f"sim_tension_N_{k}"], "--", color=c, lw=1, label=f"{k} sim")
        if d[f"servo_force_N_{k}"].notna().any():
            ax[1].plot(t, d[f"servo_force_N_{k}"], color=c, lw=2, label=f"{k} servo est.")
        if d[f"current_mA_{k}"].notna().any():
            ax[2].plot(t, d[f"current_mA_{k}"], color=c, lw=1.5, label=k)
    for axis, name in zip(("x", "y", "z"), ("#4c78a8", "#9d755d", "#555555")):
        ax[3].plot(t, d[f"tip_{axis}_mm"], color=name, lw=1.5, label=f"tip {axis}")
    ax[0].set_ylabel("length change (mm)\n+ = paid out")
    ax[1].set_ylabel("tension (N)")
    ax[2].set_ylabel("motor current (mA)")
    ax[3].set_ylabel("sim tip (mm)")
    ax[3].set_xlabel("time (s)")
    for a in ax:
        a.grid(alpha=0.3)
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="upper right", fontsize=8, ncol=3, frameon=False)
        else:
            a.text(0.5, 0.5, "no servo data (dry run)", ha="center", transform=a.transAxes, color="0.5")
    fig.suptitle(Path(path).name)
    fig.tight_layout()
    out = Path(path).with_suffix(".png")
    fig.savefig(out, dpi=120)
    print(f"wrote {out}")


if __name__ == "__main__":
    main(sys.argv[1])
