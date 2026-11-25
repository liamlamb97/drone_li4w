#!/usr/bin/env python3
"""Kiểm tra mô hình quad trong Gazebo (chạy không giao diện, bước thời gian cố định).

Chạy:  sim/check.sh       (hoặc python3 sim/tools/check_model.py sau khi source ROS)

Chưa có bộ điều khiển: script đặt thẳng tốc độ 4 motor và xem drone phản ứng
có đúng vật lý và đúng chiều hệ trục FLU (x trước, y trái, z lên) không.
"""
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml
from gen_model import build
from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

SIM_DIR = Path(__file__).resolve().parents[1]
PARAMS = yaml.safe_load((SIM_DIR / "models/quad_x450/params.yaml").read_text())
NAME = PARAMS["name"]
WORLD = "indoor"
DT = PARAMS["physics_step_s"]
W_HOVER = build(PARAMS)[1]["omega_hover"]  # cùng công thức với model.sdf
DEG = 180 / math.pi


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9


def euler(q):
    """Quaternion → (roll, pitch, yaw) theo thứ tự ZYX, đơn vị độ."""
    w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll * DEG, pitch * DEG, yaw * DEG


class Sim:
    def __init__(self):
        env = dict(os.environ, GZ_SIM_RESOURCE_PATH=str(SIM_DIR / "models"))
        world = SIM_DIR / "worlds" / f"{WORLD}.sdf"
        # Không có -r: server khởi động ở trạng thái dừng, script tự bước thời gian.
        self.proc = subprocess.Popen(["gz", "sim", "-s", str(world)], env=env, start_new_session=True,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.node = Node()
        self.lock = threading.Lock()
        self.odom = None
        self.imu = []
        self.pub = self.node.advertise(f"/{NAME}/command/motor_speed", Actuators)
        self.node.subscribe(Odometry, f"/model/{NAME}/odometry", self._on_odom)
        self.node.subscribe(IMU, f"/{NAME}/imu", self._on_imu)
        self._wait_ready()

    def _on_odom(self, msg):
        with self.lock:
            self.odom = msg

    def _on_imu(self, msg):
        with self.lock:
            self.imu.append(msg)

    def _control(self, **kw):
        req = WorldControl(**kw)
        for _ in range(5):
            ok, rep = self.node.request(f"/world/{WORLD}/control", req, WorldControl, Boolean, 3000)
            if ok and rep.data:
                return
            time.sleep(0.2)
        raise RuntimeError(f"world control thất bại: {kw}")

    def _wait_ready(self):
        deadline = time.time() + 60
        while time.time() < deadline:
            try:
                self._control(pause=True, multi_step=1)
                if self._wait_until(DT, timeout=1.0):
                    return
            except RuntimeError:
                time.sleep(0.5)
        raise RuntimeError("Gazebo không sẵn sàng sau 60 s")

    def now(self):
        with self.lock:
            return stamp(self.odom) if self.odom else -1.0

    def _wait_until(self, t, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.now() >= t - 1e-6:
                return True
            time.sleep(0.002)
        return False

    def motors(self, w):
        self.pub.publish(Actuators(velocity=list(w)))
        time.sleep(0.05)  # để plugin nhận lệnh trước khi bước tiếp

    def run(self, seconds):
        target = self.now() + seconds
        self._control(pause=True, multi_step=int(round(seconds / DT)))
        if not self._wait_until(target, timeout=60 + seconds * 20):
            raise RuntimeError(f"mô phỏng không chạy tới t={target:.3f}")

    def state(self):
        with self.lock:
            o = self.odom
        r, p, y = euler(o.pose.orientation)
        return {"t": stamp(o), "z": o.pose.position.z, "vz": o.twist.linear.z, "roll": r, "pitch": p, "yaw": y}

    def settle(self):
        """Đứng yên trên sàn 0.5 s cho tiếp xúc ổn định."""
        self.run(0.5)

    def close(self):
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            os.killpg(self.proc.pid, signal.SIGKILL)


def scaled(base, factors):
    return [base * k for k in factors]


def test_imu_at_rest(sim):
    sim.settle()
    with sim.lock:
        sim.imu.clear()
    t0 = sim.now()
    sim.run(1.0)
    with sim.lock:
        msgs = list(sim.imu)
    rate = len(msgs) / (sim.now() - t0)
    n = max(len(msgs), 1)
    ax = sum(m.linear_acceleration.x for m in msgs) / n
    ay = sum(m.linear_acceleration.y for m in msgs) / n
    az = sum(m.linear_acceleration.z for m in msgs) / n
    ok = abs(rate - PARAMS["imu"]["rate_hz"]) < 10 and abs(az - 9.81) < 0.3 and abs(ax) < 0.3 and abs(ay) < 0.3
    return ok, f"tần số {rate:.0f} Hz, gia tốc trung bình ({ax:+.2f}, {ay:+.2f}, {az:+.2f}) m/s², kỳ vọng (0, 0, +9.81)"


def test_hover(sim):
    sim.settle()
    sim.motors([1.10 * W_HOVER] * 4)
    sim.run(1.0)
    z_climb = sim.state()["z"]
    sim.motors([W_HOVER] * 4)
    sim.run(0.2)  # chờ motor ổn định (hằng số thời gian 25 ms)
    a = sim.state()
    sim.run(1.0)
    b = sim.state()
    acc = (b["vz"] - a["vz"]) / (b["t"] - a["t"])
    tilt = max(abs(b["roll"]), abs(b["pitch"]))
    ok = z_climb > PARAMS["landing_gear"]["height"] + 0.1 and abs(acc) < 0.3 and tilt < 2
    return ok, (f"ω_hover={W_HOVER:.0f} rad/s: lên tới z={z_climb:.2f} m, rồi gia tốc đứng {acc:+.3f} m/s² "
                f"(kỳ vọng ≈0), nghiêng {tilt:.2f}°")


def lift_then(sim, factors, seconds):
    """Cất lên khỏi sàn, rồi đặt tốc độ lệch quanh ω_hover và đo góc thay đổi."""
    sim.settle()
    sim.motors([1.10 * W_HOVER] * 4)
    sim.run(0.5)
    a = sim.state()
    sim.motors(scaled(1.02 * W_HOVER, factors))
    sim.run(seconds)
    b = sim.state()
    return {k: b[k] - a[k] for k in ("roll", "pitch", "yaw")}


def test_roll(sim):
    # M0 fr, M3 rr ở bên phải (y âm): tăng → bên phải nâng lên → roll ÂM trong FLU.
    d = lift_then(sim, [1.01, 0.99, 0.99, 1.01], 0.3)
    ok = d["roll"] < -2 and abs(d["pitch"]) < abs(d["roll"]) / 3 and abs(d["yaw"]) < abs(d["roll"]) / 3
    return ok, f"tăng motor phải → Δroll {d['roll']:+.1f}° (kỳ vọng âm), Δpitch {d['pitch']:+.1f}°, Δyaw {d['yaw']:+.1f}°"


def test_pitch(sim):
    # M0 fr, M2 fl ở phía trước: tăng → mũi ngóc lên → pitch ÂM trong FLU.
    d = lift_then(sim, [1.01, 0.99, 1.01, 0.99], 0.3)
    ok = d["pitch"] < -2 and abs(d["roll"]) < abs(d["pitch"]) / 3 and abs(d["yaw"]) < abs(d["pitch"]) / 3
    return ok, f"tăng motor trước → Δpitch {d['pitch']:+.1f}° (kỳ vọng âm), Δroll {d['roll']:+.1f}°, Δyaw {d['yaw']:+.1f}°"


def test_yaw(sim):
    # Cánh CCW đẩy thân quay ngược lại (CW nhìn từ trên) → yaw ÂM.
    d = lift_then(sim, [1.05, 1.05, 0.95, 0.95], 0.5)
    ok = d["yaw"] < -2 and abs(d["roll"]) < 1 and abs(d["pitch"]) < 1
    return ok, f"tăng nhóm CCW (M0, M1) → Δyaw {d['yaw']:+.1f}° (kỳ vọng âm), Δroll {d['roll']:+.1f}°, Δpitch {d['pitch']:+.1f}°"


TESTS = [("IMU đứng yên", test_imu_at_rest), ("Hover hở vòng", test_hover),
         ("Chiều roll", test_roll), ("Chiều pitch", test_pitch), ("Chiều yaw", test_yaw)]


def main():
    failed = 0
    for name, fn in TESTS:
        sim = None
        try:  # mỗi bài một server mới: trạng thái sạch, không cần reset world
            sim = Sim()
            ok, detail = fn(sim)
        except Exception as e:  # một bài lỗi không chặn các bài sau
            ok, detail = False, f"lỗi: {e}"
        finally:
            if sim:
                sim.close()
        failed += not ok
        print(f"{'PASS' if ok else 'FAIL'}  {name:<14} {detail}", flush=True)
    print(f"\n{len(TESTS) - failed}/{len(TESTS)} PASS")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
