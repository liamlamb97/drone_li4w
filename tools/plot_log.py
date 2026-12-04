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
# Thứ tự = giá trị enum FlightState (types.hpp): trạng thái mới ở cuối.
STATES = ["DISARMED", "ARMED", "FLYING", "LANDING", "FAULT", "STARTING", "ALT_MANUAL", "BLIND_LANDING"]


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

    has_esc = "esc_rpm1" in rows[0]  # log cũ (trước chu trình bay thật) không có cột ESC
    n_plots = 6 + (2 if has_esc else 0)
    fig, ax = plt.subplots(n_plots, 1, figsize=(11, 15 + (5 if has_esc else 0)), sharex=True)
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
    if has_esc:
        # Hình ESC: rpm (đường liền) + ga % (đứt) + điện áp + mã lỗi.
        for m in range(1, 5):
            ax[6].plot(tt, col(f"esc_rpm{m}"), lw=1, label=f"M{m} rpm")
            ax[6].plot(tt, col(f"esc_pct{m}"), "--", lw=0.8, alpha=0.6)
        ax[6].set_ylabel("ESC rpm (liền) / ga % (đứt)")
        ax[6].legend(loc="upper right", ncol=4)
        ax6b = ax[6].twinx()
        ax6b.plot(tt, col("batt_v"), color="k", lw=1, label="pin (V)")
        err = [max(float(rows[i][f"esc_err{m}"]) for m in range(1, 5)) for i in keep]
        ax6b.step(tt, err, where="post", color="tab:red", lw=1, label="mã lỗi lớn nhất")
        ax6b.set_ylabel("V / mã lỗi")
        ax6b.legend(loc="lower right")
        # Hình ToF: mẫu thô vs ước lượng (range_m trống khi chu kỳ đó không có mẫu).
        raw = [(t[i], float(rows[i]["range_m"])) for i in keep if rows[i]["range_m"] not in ("", "nan")]
        if raw:
            ax[7].plot([x for x, _ in raw], [y for _, y in raw], ".", ms=3, label="ToF thô (range_m)")
        ax[7].plot(tt, col("alt"), label="độ cao ước lượng")
        ax[7].set_ylabel("ToF / độ cao (m)")
        ax[7].legend(loc="upper right")
    ax[-1].set_xlabel("t (s)")
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(Path(a.log).name)
    fig.tight_layout()
    out = a.out or str(Path(a.log).with_suffix(".png"))
    fig.savefig(out, dpi=90)
    print(out)


if __name__ == "__main__":
    main()
