#!/usr/bin/env python3
"""Vẽ log của drone_sim: góc, tốc độ quay, độ cao, motor, trạng thái.

Chạy:  python3 tools/plot_log.py logs/scenarios/step_roll.csv [--out hình.png] [--from 7 --to 11]
Mặc định lưu PNG cạnh file log (cùng tên, đuôi .png).
"""
import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

D = 180 / math.pi
STATES = ["DISARMED", "ARMED", "FLYING", "LANDING", "FAULT"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--out")
    ap.add_argument("--from", dest="t0", type=float, default=None)
    ap.add_argument("--to", dest="t1", type=float, default=None)
    a = ap.parse_args()

    rows = list(csv.DictReader(open(a.log)))
    t = [float(r["t"]) for r in rows]
    keep = [i for i, x in enumerate(t) if (a.t0 is None or x >= a.t0) and (a.t1 is None or x <= a.t1)]
    col = lambda k, s=1.0: [float(rows[i][k]) * s for i in keep]  # noqa: E731
    tt = [t[i] for i in keep]

    fig, ax = plt.subplots(6, 1, figsize=(11, 15), sharex=True)
    for i, (k, name) in enumerate([("roll", "Roll"), ("pitch", "Pitch")]):
        ax[i].plot(tt, col(f"{k}_sp", D), "k--", lw=1, label="đặt")
        ax[i].plot(tt, col(k, D), label="ước lượng")
        ax[i].plot(tt, col(f"true_{k}", D), alpha=0.7, label="thật (Gazebo)")
        ax[i].set_ylabel(f"{name} (°)")
        ax[i].legend(loc="upper right")
    ax[2].plot(tt, col("rate_sp_z", D), "k--", lw=1, label="yaw rate đặt")
    ax[2].plot(tt, col("gz", D), alpha=0.7, label="gyro z")
    ax[2].set_ylabel("Yaw rate (°/s)")
    ax[2].legend(loc="upper right")
    GEAR = 0.10  # gốc mô hình cách sàn khi đứng trên sàn
    ax[3].plot(tt, col("h_sp"), "k--", lw=1, label="độ cao đặt")
    ax[3].plot(tt, col("alt"), label="ước lượng")
    ax[3].plot(tt, [float(rows[i]["true_alt"]) - GEAR for i in keep], alpha=0.7, label="thật (Gazebo)")
    ax[3].set_ylabel("Độ cao (m)")
    ax3b = ax[3].twinx()
    ax3b.plot(tt, col("vz_sp"), ":", color="tab:red", lw=1, label="v_z đặt")
    ax3b.plot(tt, col("vz"), color="tab:red", alpha=0.5, lw=1, label="v_z")
    ax3b.set_ylabel("v_z (m/s)", color="tab:red")
    ax[3].legend(loc="upper left")
    ax3b.legend(loc="upper right")
    for m in range(4):
        ax[4].plot(tt, col(f"m{m}"), lw=1, label=f"M{m}")
    ax[4].plot(tt, col("collective"), "k--", lw=1, label="ga tổng")
    ax[4].set_ylabel("Lực đẩy (0..1)")
    ax[4].legend(loc="upper right", ncol=5)
    ax[5].step(tt, [STATES.index(rows[i]["state"]) for i in keep], where="post")
    ax[5].set_yticks(range(len(STATES)), STATES)
    ax[5].set_xlabel("t (s)")
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(Path(a.log).name)
    fig.tight_layout()
    out = a.out or str(Path(a.log).with_suffix(".png"))
    fig.savefig(out, dpi=90)
    print(out)


if __name__ == "__main__":
    main()
