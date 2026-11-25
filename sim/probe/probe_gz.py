#!/usr/bin/env python3
"""Bản đo 2a (sim v2): ba điều chưa biết về Gazebo 8.15 quyết định cách làm lực cản / log.
M1: wrench persistent gửi lặp lại thì thay thế hay cộng dồn?
M2: twist trong odometry ở hệ thân hay hệ world?
M3: topic motor_speed/<i> báo rad/s thật hay đã chia rotorVelocitySlowdownSim?
Chạy:  python3 sim/probe/probe_gz.py   (tự bật / tắt server không giao diện, không đụng phần cứng)."""
import math, os, signal, subprocess, sys, tempfile, threading, time

from gz.msgs10 import (actuators_pb2, boolean_pb2, entity_wrench_pb2, odometry_pb2, pose_pb2,
                       world_control_pb2, double_pb2)
from gz.transport13 import Node

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
W, M = "indoor", "quad_x450"

world = open(os.path.join(ROOT, "sim/worlds/indoor.sdf")).read().replace(
    '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
    '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n'
    '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>')
wf = tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False); wf.write(world); wf.close()
env = dict(os.environ, GZ_SIM_RESOURCE_PATH=os.path.join(ROOT, "sim/models"))
srv = subprocess.Popen(["gz", "sim", "-s", "--seed", "1", wf.name], env=env, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, start_new_session=True)
node = Node()
odom, mspeed, lock = {}, {}, threading.Lock()

def on_odom(m):
    with lock:
        odom["p"] = (m.pose.position.x, m.pose.position.y, m.pose.position.z)
        odom["v"] = (m.twist.linear.x, m.twist.linear.y, m.twist.linear.z)
        odom["t"] = m.header.stamp.sec + m.header.stamp.nsec * 1e-9

def on_ms(m):
    with lock:
        mspeed["w"] = list(m.velocity) if hasattr(m, "velocity") else m.data

node.subscribe(odometry_pb2.Odometry, f"/model/{M}/odometry", on_odom)
node.subscribe(actuators_pb2.Actuators, f"/{M}/motor_speed/0", on_ms)
motors = node.advertise(f"/{M}/command/motor_speed", actuators_pb2.Actuators)
wpub = node.advertise(f"/world/{W}/wrench/persistent", entity_wrench_pb2.EntityWrench)
wclr = node.advertise(f"/world/{W}/wrench/clear", entity_wrench_pb2.EntityWrench)

def step(n):
    r = world_control_pb2.WorldControl(); r.pause = True; r.multi_step = n
    ok, rep = node.request(f"/world/{W}/control", r, world_control_pb2.WorldControl, boolean_pb2.Boolean, 5000)
    return ok and rep.data

def set_pose(x, y, z, yaw):
    p = pose_pb2.Pose(); p.name = M; p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.w, p.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
    ok, rep = node.request(f"/world/{W}/set_pose", p, pose_pb2.Pose, boolean_pb2.Boolean, 5000)
    return ok and rep.data

def wrench(msgpub, fx):
    w = entity_wrench_pb2.EntityWrench(); w.entity.name = M; w.entity.type = 2  # MODEL
    w.wrench.force.x = fx
    msgpub.publish(w)

def snap():
    with lock:
        return dict(odom), dict(mspeed)

def accel_x(dur_steps):
    v0 = snap()[0]["v"]; t0 = snap()[0]["t"]
    step(dur_steps); time.sleep(0.05)
    o = snap()[0]
    return (o["p"], o["v"]), [(o["v"][i] - v0[i]) / (o["t"] - t0) for i in range(3)]

try:
    for _ in range(100):
        if step(1): break
        time.sleep(0.2)
    step(10); time.sleep(0.2)
    # M2: đặt drone ở 5 m, quay yaw 90°, đẩy +x WORLD: twist ở hệ world → v.x tăng; ở hệ thân → v.y.
    set_pose(0, 0, 5, math.pi / 2); step(2); time.sleep(0.1)
    wrench(wpub, 10.0); time.sleep(0.1)
    (p, v), a1 = accel_x(100)
    print(f"M2 twist sau 0.1 s đẩy +x world, yaw 90°: v = ({v[0]:+.3f}, {v[1]:+.3f}, {v[2]:+.3f}) m/s, "
          f"vị trí = ({p[0]:+.4f}, {p[1]:+.4f})")
    print("   → twist ở hệ", "WORLD" if abs(v[0]) > abs(v[1]) else "THÂN (FLU)")
    # M1: gửi persistent lần 2 (cùng 10 N). Thay thế → gia tốc x giữ nguyên; cộng dồn → gấp đôi.
    wrench(wpub, 10.0); time.sleep(0.1)
    _, a2 = accel_x(100)
    wrench(wclr, 0.0); time.sleep(0.1)
    _, a3 = accel_x(100)
    print(f"M1 gia tốc ngang |a| (m/s²): 1 lần gửi {math.hypot(a1[0],a1[1]):.3f}, gửi lần 2 {math.hypot(a2[0],a2[1]):.3f}, "
          f"sau clear {math.hypot(a3[0],a3[1]):.3f}")
    print("   → persistent", "CỘNG DỒN" if math.hypot(a2[0],a2[1]) > 1.5 * math.hypot(a1[0],a1[1]) else "THAY THẾ / không đổi")
    # M3: lệnh 500 rad/s, đợi 1 s, đọc topic motor_speed/0.
    set_pose(0, 0, 5, 0)
    for _ in range(20):
        a = actuators_pb2.Actuators(); a.velocity.extend([500.0] * 4); motors.publish(a); time.sleep(0.01); step(50)
    time.sleep(0.1)
    print(f"M3 lệnh 500 rad/s → motor_speed/0 đọc: {snap()[1].get('w')}")
finally:
    os.killpg(srv.pid, signal.SIGTERM); os.unlink(wf.name)
