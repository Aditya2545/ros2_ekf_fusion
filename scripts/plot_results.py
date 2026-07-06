#!/usr/bin/env python3
"""Plot the trajectories and error curves produced by offline_eval.

Usage:
    ros2 run ros2_ekf_fusion offline_eval trajectory.csv
    python3 scripts/plot_results.py trajectory.csv
Writes docs/evaluation.png.
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "trajectory.csv"
    cols = {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for key, value in row.items():
                cols.setdefault(key, []).append(float(value))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

    ax1.plot(cols["x_true"], cols["y_true"], "k-", lw=2, label="Ground truth")
    ax1.plot(cols["x_dr"], cols["y_dr"], "r--", lw=1.5,
             label="Dead reckoning (wheel odom)")
    ax1.plot(cols["x_ekf"], cols["y_ekf"], "b-", lw=1.5,
             label="EKF (odom + IMU)")
    ax1.set_xlabel("x [m]")
    ax1.set_ylabel("y [m]")
    ax1.set_title("Trajectory")
    ax1.axis("equal")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    ax2.plot(cols["t"], cols["err_dr"], "r--", label="Dead reckoning")
    ax2.plot(cols["t"], cols["err_ekf"], "b-", label="EKF")
    ax2.set_xlabel("t [s]")
    ax2.set_ylabel("position error [m]")
    ax2.set_title("Position error vs. time")
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    fig.suptitle("ros2_ekf_fusion — offline evaluation (seed 42)")
    fig.tight_layout()
    os.makedirs("docs", exist_ok=True)
    out = "docs/evaluation.png"
    fig.savefig(out, dpi=130)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
