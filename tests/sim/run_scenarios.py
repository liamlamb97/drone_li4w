#!/usr/bin/env python3
"""Chạy bộ điều khiển qua từng kịch bản trong Gazebo rồi chấm điểm từ log.

Chạy:  tests/sim/run_scenarios.sh [tên_kịch_bản ...]
Mỗi kịch bản: một server Gazebo mới (không giao diện) → drone_sim → tắt server →
đọc logs/scenarios/<tên>.csv và kiểm tra. In bảng PASS/FAIL, mã thoát 1 nếu có FAIL.
"""
import csv
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCEN = ROOT / "tests/sim/scenarios"
LOGS = ROOT / "logs/scenarios"
DRONE_SIM = ROOT / "build/drone_sim"
D = 180 / math.pi


# ---------- chạy ----------
def run_one(name):
    log = LOGS / f"{name}.csv"
    server = subprocess.run([str(ROOT / "sim/server.sh")], capture_output=True, text=True, check=True)
    pgid = int(server.stdout.strip())
    try:
        proc = subprocess.run([str(DRONE_SIM), "--scenario", str(SCEN / f"{name}.csv"), "--log", str(log)],
                              cwd=ROOT, capture_output=True, text=True, timeout=180)
    finally:
        try:
            os.killpg(pgid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        time.sleep(1.0)
    return proc.returncode, proc.stderr, log


# ---------- đọc log ----------
class Log:
    def __init__(self, path):
        self.rows = []
        with open(path) as f:
            for r in csv.DictReader(f):
                self.rows.append({k: (v if k == "state" else float(v)) for k, v in r.items()})
        t0 = self.rows[0]["t"] - 0.005
        for r in self.rows:
            r["rel"] = r["t"] - t0  # thời gian theo kịch bản

    def window(self, a, b):
        return [r for r in self.rows if a <= r["rel"] < b]

    def first(self, pred, after=0.0):
        return next((r for r in self.rows if r["rel"] >= after and pred(r)), None)


def tilt_true(r):
    return max(abs(r["true_roll"]), abs(r["true_pitch"])) * D


GEAR = 0.10  # gốc mô hình cách sàn chừng này khi đứng trên sàn


def h_true(r):
    return r["true_alt"] - GEAR


def motors_off(r):
    return all(r[f"m{i}"] == 0.0 for i in range(4))


def yaw_rate_true(rows):
    """Tốc độ yaw thật trung bình (°/s) trên cửa sổ, có xử lý quấn góc."""
    total = 0.0
    for a, b in zip(rows, rows[1:]):
        d = b["true_yaw"] - a["true_yaw"]
        d = (d + math.pi) % (2 * math.pi) - math.pi
        total += d
    return total * D / (rows[-1]["rel"] - rows[0]["rel"])


# ---------- chấm điểm ----------
def check_hover(L, err):
    w = L.window(7.0, 12.5)
    tilt = max(tilt_true(r) for r in w)
    est = max(max(abs(r["roll"] - r["true_roll"]), abs(r["pitch"] - r["true_pitch"])) for r in w) * D
    states = {r["state"] for r in w}
    hs = [h_true(r) for r in w]
    alt_err = max(abs(h_true(r) - r["alt"]) for r in w)
    ok = (tilt < 2.0 and est < 1.5 and states == {"FLYING"} and 0.7 < min(hs) and max(hs) < 1.4
          and max(hs) - min(hs) < 0.10 and alt_err < 0.05)
    return ok, (f"nghiêng thật ≤ {tilt:.2f}° (< 2), sai số góc ≤ {est:.2f}° (< 1.5), trạng thái {sorted(states)}, "
                f"độ cao {min(hs):.2f}..{max(hs):.2f} m (dao động < 0.10), sai số độ cao ≤ {alt_err:.3f} m (< 0.05)")


def check_alt_hold(L, err):
    h0 = sum(h_true(r) for r in L.window(8.0, 9.0)) / len(L.window(8.0, 9.0))
    w_push = L.window(9.5, 10.0)
    vz = (h_true(w_push[-1]) - h_true(w_push[0])) / (w_push[-1]["rel"] - w_push[0]["rel"])
    sp = (0.5 - 0.05) / 0.95 * 1.0
    peak = max(h_true(r) for r in L.window(10.0, 11.0))
    w_hold = L.window(11.0, 14.0)
    hs = [h_true(r) for r in w_hold]
    released = h_true(L.first(lambda r: True, after=10.0))
    ok = abs(vz - sp) < 0.1 and peak - released < 0.10 and max(hs) - min(hs) < 0.08 and min(hs) > h0 + 0.3
    return ok, (f"giữ {h0:.2f} m; gạt lên: v_z {vz:.2f} m/s (đặt {sp:.2f} ±0.1); thả ở {released:.2f} m, "
                f"vọt thêm {peak - released:.3f} m (< 0.10); giữ {min(hs):.2f}..{max(hs):.2f} m (dao động < 0.08)")


def check_land(L, err):
    armed = L.first(lambda r: r["state"] == "ARMED", after=8.0)
    if not armed:
        return False, "không về ARMED (không phát hiện đã đáp)"
    dis = L.first(lambda r: r["state"] == "DISARMED", after=armed["rel"])
    tilt = max(tilt_true(r) for r in L.window(8.0, armed["rel"]))
    idle = all(r["m0"] < 0.1 for r in L.window(armed["rel"] + 0.01, (dis or armed)["rel"]))
    t_dis = dis["rel"] - armed["rel"] if dis else None
    ok = h_true(armed) < 0.05 and tilt < 5 and idle and t_dis is not None and 4.9 <= t_dis <= 5.1
    t_dis_s = f"{t_dis:.2f} s" if t_dis is not None else "không"
    return ok, (f"ARMED sau {armed['rel'] - 8.0:.1f} s, độ cao thật {h_true(armed):.3f} m, nghiêng ≤ {tilt:.1f}°, "
                f"motor chạy không tải: {idle}, tự disarm sau {t_dis_s} (5)")


def check_ceiling(L, err):
    w = L.window(7.0, 14.0)
    top = max(h_true(r) for r in w)
    end = h_true(L.window(13.5, 14.0)[0])
    ok = top < 2.6 and abs(end - 2.5) < 0.1
    return ok, f"cao nhất {top:.2f} m (< 2.6), cuối cùng {end:.2f} m (2.5 ±0.1)"


def check_range_loss(L, err):
    land = L.first(lambda r: r["state"] == "LANDING", after=8.0)
    dis = L.first(lambda r: r["state"] == "DISARMED", after=8.0)
    if not land or not dis:
        return False, f"không thấy LANDING / DISARMED (LANDING={bool(land)}, DISARMED={bool(dis)})"
    t_land, t_dis = land["rel"] - 8.0, dis["rel"] - land["rel"]
    tilt = max(tilt_true(r) for r in L.window(land["rel"], dis["rel"]))
    # Hết hạn 0.3 s tính từ mẫu ToF tốt cuối cùng, mẫu này cũ tối đa 20 ms (50 Hz).
    ok = t_land <= 0.32 and 4.99 <= t_dis <= 5.02 and tilt < 5.0 and "mất độ cao" in err and motors_off(dis)
    return ok, (f"LANDING (hở vòng) sau {t_land:.3f} s (0.28..0.32), DISARMED sau {t_dis:.2f} s nữa (5), "
                f"nghiêng ≤ {tilt:.1f}°, độ cao {h_true(land):.2f} → {h_true(dis):.2f} m")


def check_step(L, err, key, sign):
    target = sign * 20.0
    w = L.window(8.0, 9.0)
    rise = next((r["rel"] - 8.0 for r in w if sign * r[f"true_{key}"] * D >= 0.9 * 20.0), None)
    peak = max(sign * r[f"true_{key}"] * D for r in w)
    other = "pitch" if key == "roll" else "roll"
    cross = max(abs(r[f"true_{other}"]) * D for r in L.window(8.0, 10.0))
    back = L.first(lambda r: abs(r[f"true_{key}"]) * D < 2.0, after=9.0)
    back_t = back["rel"] - 9.0 if back else None
    ok = rise is not None and rise <= 0.6 and peak <= 24.0 and cross < 3.0 and back_t is not None and back_t <= 0.6
    rise_s = f"{rise:.2f} s" if rise is not None else "không tới"
    back_s = f"{back_t:.2f} s" if back_t is not None else "không về"
    return ok, (f"{key} đặt {target:+.0f}°: lên 90% sau {rise_s} (≤ 0.6), đỉnh {sign * peak:+.1f}° (vọt ≤ 20%), "
                f"trục kia ≤ {cross:.1f}°, thả cần về < 2° sau {back_s}")


def check_yaw(L, err):
    sp = (0.5 - 0.05) / 0.95 * 180.0
    rate = yaw_rate_true(L.window(9.0, 10.0))
    after = abs(yaw_rate_true(L.window(10.7, 12.0)))
    tilt = max(tilt_true(r) for r in L.window(8.0, 12.0))
    ok = abs(rate - sp) <= 0.15 * sp and after < 5.0 and tilt < 3.0
    return ok, f"yaw đặt {sp:.0f} °/s: đo {rate:.0f} °/s (±15%), sau khi thả {after:.1f} °/s (< 5), nghiêng ≤ {tilt:.1f}°"


def check_kill(L, err):
    r = L.first(lambda r: True, after=8.0)
    ok = r["state"] == "DISARMED" and motors_off(r)
    return ok, f"chu kỳ đầu tiên sau khi bấm (t={r['rel']:.3f} s): {r['state']}, motor = {[r[f'm{i}'] for i in range(4)]}"


def check_link_loss(L, err):
    land = L.first(lambda r: r["state"] == "LANDING")
    dis = L.first(lambda r: r["state"] == "DISARMED", after=8.0)
    if not land or not dis:
        return False, f"không thấy LANDING / DISARMED (LANDING={bool(land)}, DISARMED={bool(dis)})"
    t_land, t_dis = land["rel"] - 8.0, dis["rel"] - land["rel"]
    tilt = max(tilt_true(r) for r in L.window(land["rel"], dis["rel"]))
    mid = L.window(land["rel"] + 0.8, land["rel"] + 1.3)
    vz = (h_true(mid[-1]) - h_true(mid[0])) / (mid[-1]["rel"] - mid[0]["rel"])
    ok = (0.5 <= t_land <= 0.52 and abs(vz + 0.5) < 0.1 and h_true(dis) < 0.05 and "hạ cánh xong" in err
          and tilt < 5.0 and motors_off(dis))
    return ok, (f"LANDING sau {t_land:.3f} s (0.5), hạ {vz:.2f} m/s (−0.5 ±0.1), DISARMED vì chạm đất sau "
                f"{t_dis:.2f} s, nghiêng ≤ {tilt:.1f}°, độ cao {h_true(land):.2f} → {h_true(dis):.3f} m")


def check_imu_loss(L, err):
    f = L.first(lambda r: r["state"] == "FAULT", after=8.0)
    if not f:
        return False, "không vào FAULT"
    dt = f["rel"] - 8.0
    ok = dt <= 0.030 and motors_off(f)
    return ok, f"FAULT sau {dt * 1000:.0f} ms (≤ 30), motor = 0: {motors_off(f)}"


def check_motor_fail(L, err):
    f = L.first(lambda r: r["state"] == "FAULT", after=8.0)
    if not f:
        return False, "không vào FAULT"
    dt = f["rel"] - 8.0
    ok = dt <= 1.0 and motors_off(f) and all(motors_off(r) for r in L.rows if r["rel"] >= f["rel"])
    return ok, f"FAULT sau {dt:.2f} s (≤ 1.0, lý do trong log), motor = 0 từ đó về sau: {ok}"


def check_arm_denied(L, err):
    armed = any(r["state"] != "DISARMED" for r in L.rows)
    a = "từ chối arm: chưa hiệu chuẩn gyro" in err
    b = "từ chối arm: cần trái chưa ở giữa" in err
    ok = not armed and a and b
    return ok, f"chưa từng arm: {not armed}; từ chối vì chưa hiệu chuẩn: {a}; từ chối vì cần trái lệch: {b}"


CHECKS = {
    "hover": check_hover,
    "step_roll": lambda L, e: check_step(L, e, "roll", +1),
    "step_pitch": lambda L, e: check_step(L, e, "pitch", -1),
    "yaw": check_yaw,
    "kill": check_kill,
    "link_loss": check_link_loss,
    "imu_loss": check_imu_loss,
    "motor_fail": check_motor_fail,
    "arm_denied": check_arm_denied,
    "alt_hold": check_alt_hold,
    "land": check_land,
    "ceiling": check_ceiling,
    "range_loss": check_range_loss,
}


def main():
    names = sys.argv[1:] or list(CHECKS)
    LOGS.mkdir(parents=True, exist_ok=True)
    failed = 0
    for name in names:
        code, err, log = run_one(name)
        if code != 0:
            ok, detail = False, f"drone_sim thoát mã {code}: {err.strip().splitlines()[-1] if err.strip() else ''}"
        else:
            try:
                ok, detail = CHECKS[name](Log(log), err)
            except Exception as e:  # log hỏng / thiếu dữ liệu
                ok, detail = False, f"lỗi khi chấm: {e}"
        failed += not ok
        print(f"{'PASS' if ok else 'FAIL'}  {name:<11} {detail}", flush=True)
    print(f"\n{len(names) - failed}/{len(names)} PASS  (log: {LOGS})")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
