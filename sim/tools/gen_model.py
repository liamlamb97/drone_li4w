#!/usr/bin/env python3
"""Sinh mô hình Gazebo (model.sdf, model.config) và world từ params.yaml.

Chạy:  python3 sim/tools/gen_model.py [đường_dẫn_params.yaml]
Mặc định đọc sim/models/quad_x450/params.yaml. Không sửa tay các file sinh ra.

Hệ trục thân FLU: x trước, y trái, z lên.
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml

SIM_DIR = Path(__file__).resolve().parents[1]
DEFAULT_PARAMS = SIM_DIR / "models" / "quad_x450" / "params.yaml"
GRAVITY = 9.81

# Dấu (x, y) của từng góc trong hệ FLU: phải là y âm.
CORNER_SIGN = {"fr": (1, -1), "rl": (-1, 1), "fl": (1, 1), "rr": (-1, -1)}


# ---------- quán tính ----------
def box_inertia(m, sx, sy, sz):
    return np.diag([m * (sy**2 + sz**2) / 12, m * (sx**2 + sz**2) / 12, m * (sx**2 + sy**2) / 12])


def vcyl_inertia(m, r, h):
    """Trụ đứng, trục dọc theo z."""
    i = m * (3 * r**2 + h**2) / 12
    return np.diag([i, i, m * r**2 / 2])


def rod_inertia(m, r, length, u):
    """Trụ dài theo vector đơn vị u."""
    u = np.asarray(u, float).reshape(3, 1)
    perp = np.eye(3) - u @ u.T
    return (m * length**2 / 12 + m * r**2 / 4) * perp + (m * r**2 / 2) * (u @ u.T)


def combine(parts):
    """parts: list (mass, pos, I_about_own_com). Trả về (mass, com, I_about_com)."""
    mass = sum(m for m, _, _ in parts)
    com = sum(m * np.asarray(p, float) for m, p, _ in parts) / mass
    inertia = np.zeros((3, 3))
    for m, p, i_own in parts:
        d = np.asarray(p, float) - com
        inertia += i_own + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


# ---------- SDF helpers ----------
def f(x):
    return f"{x:.6g}"


def vec(v):
    return " ".join(f(x) for x in v)


def inertial_xml(mass, com, inertia):
    i = inertia
    return f"""<inertial>
        <pose>{vec(com)} 0 0 0</pose>
        <mass>{f(mass)}</mass>
        <inertia>
          <ixx>{f(i[0,0])}</ixx><ixy>{f(i[0,1])}</ixy><ixz>{f(i[0,2])}</ixz>
          <iyy>{f(i[1,1])}</iyy><iyz>{f(i[1,2])}</iyz><izz>{f(i[2,2])}</izz>
        </inertia>
      </inertial>"""


def material(rgba):
    c = vec(rgba)
    return f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>"


def visual(name, pose, geometry, rgba):
    return f"""<visual name="{name}">
        <pose>{vec(pose)}</pose>
        <geometry>{geometry}</geometry>
        {material(rgba)}
      </visual>"""


def box_geom(size):
    return f"<box><size>{vec(size)}</size></box>"


def cyl_geom(r, length):
    return f"<cylinder><radius>{f(r)}</radius><length>{f(length)}</length></cylinder>"


def noise(stddev, bias_stddev):
    return f"""<noise type="gaussian"><mean>0</mean><stddev>{f(stddev)}</stddev>
              <bias_mean>0</bias_mean><bias_stddev>{f(bias_stddev)}</bias_stddev></noise>"""


# ---------- model ----------
def build(p):
    name = p["name"]
    half = p["wheelbase_m"] / 2
    off = half / math.sqrt(2)  # toạ độ x, y của motor
    gear = p["landing_gear"]
    rotor = p["rotor"]

    parts, visuals = [], []
    grey, dark = (0.3, 0.3, 0.3, 1), (0.1, 0.1, 0.1, 1)
    for cname, c in p["components"].items():
        parts.append((c["mass"], c["pos"], box_inertia(c["mass"], *c["size"])))
        rgba = (0.9, 0.7, 0.1, 1) if cname == "battery" else grey
        visuals.append(visual(cname, [*c["pos"], 0, 0, 0], box_geom(c["size"]), rgba))

    motors = []
    for idx, m in enumerate(p["motors"]):
        sx, sy = CORNER_SIGN[m["corner"]]
        x, y = sx * off, sy * off
        motors.append({"idx": idx, "x": x, "y": y, "spin": m["spin"], "corner": m["corner"]})
        yaw = math.atan2(y, x)
        u = (math.cos(yaw), math.sin(yaw), 0)
        arm = p["arm"]
        parts.append((arm["mass"], (x / 2, y / 2, 0), rod_inertia(arm["mass"], arm["radius"], half, u)))
        # Tay phía trước màu đỏ để nhìn ra mũi drone.
        arm_rgba = (0.8, 0.1, 0.1, 1) if m["corner"] in ("fr", "fl") else grey
        visuals.append(visual(f"arm_{idx}", (x / 2, y / 2, 0, 0, math.pi / 2, yaw),
                              cyl_geom(arm["radius"], half), arm_rgba))
        mo = p["motor"]
        mz = p["motor_height_m"] - mo["height"] / 2
        parts.append((mo["mass"], (x, y, mz), vcyl_inertia(mo["mass"], mo["radius"], mo["height"])))
        visuals.append(visual(f"motor_{idx}", (x, y, mz, 0, 0, 0), cyl_geom(mo["radius"], mo["height"]), dark))

    leg_m = gear["mass_total"] / 4
    fo, gh = gear["foot_offset_m"], gear["height"]
    feet = []
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        pos = (sx * fo, sy * fo, -gh / 2)
        parts.append((leg_m, pos, vcyl_inertia(leg_m, 0.005, gh)))
        visuals.append(visual(f"leg_{i}", (*pos, 0, 0, 0), cyl_geom(0.005, gh), dark))
        feet.append((sx * fo, sy * fo, -gh + 0.01))

    base_mass, com, inertia = combine(parts)

    collisions = [f"""<collision name="body_collision">
        <geometry>{box_geom(p["components"]["center_plates"]["size"])}</geometry>
      </collision>"""]
    for i, foot in enumerate(feet):
        collisions.append(f"""<collision name="foot_{i}">
        <pose>{vec(foot)} 0 0 0</pose>
        <geometry><sphere><radius>0.01</radius></sphere></geometry>
      </collision>""")

    imu = p["imu"]
    ang = "".join(f"<{a}>{noise(imu['gyro_noise_stddev'], imu['gyro_bias_stddev'])}</{a}>" for a in "xyz")
    lin = "".join(f"<{a}>{noise(imu['accel_noise_stddev'], imu['accel_bias_stddev'])}</{a}>" for a in "xyz")
    sensor = f"""<sensor name="imu" type="imu">
        <pose>{vec(imu["pos"])} 0 0 0</pose>
        <always_on>1</always_on>
        <update_rate>{imu["rate_hz"]}</update_rate>
        <topic>/{name}/imu</topic>
        <imu>
          <angular_velocity>{ang}</angular_velocity>
          <linear_acceleration>{lin}</linear_acceleration>
        </imu>
      </sensor>"""

    rz = p["rotor_height_m"]
    rm, rd = rotor["mass"], rotor["diameter_m"]
    rotor_inertia = np.diag([1e-6, rm * rd**2 / 12, rm * rd**2 / 12])
    k_f = rotor["max_thrust_n"] / rotor["max_rot_velocity"] ** 2
    rotor_links, plugins = [], []
    for m in motors:
        i = m["idx"]
        rgba = (0.9, 0.3, 0.3, 0.6) if m["spin"] == "ccw" else (0.3, 0.3, 0.9, 0.6)
        rotor_links.append(f"""<link name="rotor_{i}">
      <pose>{f(m["x"])} {f(m["y"])} {f(rz)} 0 0 0</pose>
      {inertial_xml(rm, (0, 0, 0), rotor_inertia)}
      {visual("disc", (0, 0, 0, 0, 0, 0), cyl_geom(rd / 2, 0.004), rgba)}
      {visual("blade", (0, 0, 0.003, 0, 0, 0), box_geom((rd, 0.02, 0.002)), dark)}
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent>
      <child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>""")
        plugins.append(f"""<plugin filename="gz-sim-multicopter-motor-model-system"
            name="gz::sim::systems::MulticopterMotorModel">
      <robotNamespace>{name}</robotNamespace>
      <jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}</linkName>
      <turningDirection>{m["spin"]}</turningDirection>
      <timeConstantUp>{f(rotor["time_constant_up"])}</timeConstantUp>
      <timeConstantDown>{f(rotor["time_constant_down"])}</timeConstantDown>
      <maxRotVelocity>{f(rotor["max_rot_velocity"])}</maxRotVelocity>
      <motorConstant>{f(k_f)}</motorConstant>
      <momentConstant>{f(rotor["moment_constant"])}</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <actuator_number>{i}</actuator_number>
      <rotorDragCoefficient>{f(rotor["rotor_drag_coefficient"])}</rotorDragCoefficient>
      <rollingMomentCoefficient>{f(rotor["rolling_moment_coefficient"])}</rollingMomentCoefficient>
      <motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>""")
    plugins.append(f"""<plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_publish_frequency>200</odom_publish_frequency>
    </plugin>""")

    nl = "\n      "
    model_sdf = f"""<?xml version="1.0"?>
<!-- SINH TỰ ĐỘNG bởi sim/tools/gen_model.py từ params.yaml. Không sửa tay. -->
<sdf version="1.9">
  <model name="{name}">
    <link name="base_link">
      {inertial_xml(base_mass, com, inertia)}
      {nl.join(visuals)}
      {nl.join(collisions)}
      {sensor}
    </link>
    {(nl[:-2]).join(rotor_links)}
    {(nl[:-2]).join(plugins)}
  </model>
</sdf>
"""
    total_mass = base_mass + 4 * rm
    w_hover = math.sqrt(total_mass * GRAVITY / (4 * k_f))
    summary = {
        "total_mass_kg": total_mass,
        "base_com_m": com.tolist(),
        "base_inertia_diag": np.diag(inertia).tolist(),
        "k_f": k_f,
        "omega_hover": w_hover,
        "hover_fraction_of_max": w_hover / rotor["max_rot_velocity"],
        "spawn_z": gh,
        "motors": motors,
    }
    return model_sdf, summary


def model_config(name):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Quad X sinh từ params.yaml (drone_li4w)</description>
</model>
"""


def room_model(walls):
    if not walls:
        return ""
    return f"""    <model name="room">
      <static>true</static>
      {chr(10).join(walls)}
    </model>
"""


def world_sdf(p, spawn_z):
    name = p["name"]
    walls = []
    room, height, thick = p.get("room_size_m", 6.0), 3.0, 0.1
    ground = max(200.0, 2 * room)  # m, mặt đất đủ rộng để bay tự do khi không có tường
    for i, (x, y, sx, sy) in enumerate([] if room <= 0 else  # room_size_m = 0: không có tường
                                       [(room / 2, 0, thick, room), (-room / 2, 0, thick, room),
                                        (0, room / 2, room, thick), (0, -room / 2, room, thick)]):
        g = box_geom((sx, sy, height))
        walls.append(f"""<link name="wall_{i}">
        <pose>{f(x)} {f(y)} {f(height / 2)} 0 0 0</pose>
        <collision name="c"><geometry>{g}</geometry></collision>
        <visual name="v"><geometry>{g}</geometry>{material((0.85, 0.85, 0.8, 1))}</visual>
      </link>""")
    return f"""<?xml version="1.0"?>
<!-- SINH TỰ ĐỘNG bởi sim/tools/gen_model.py từ params.yaml. -->
<sdf version="1.9">
  <world name="indoor">
    <physics name="1ms" type="ignored">
      <max_step_size>{f(p["physics_step_s"])}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{f(ground)} {f(ground)}</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>{f(ground)} {f(ground)}</size></plane></geometry>
          {material((0.6, 0.6, 0.6, 1))}</visual>
      </link>
    </model>

{room_model(walls)}
    <include>
      <uri>model://{name}</uri>
      <pose>0 0 {f(spawn_z)} 0 0 0</pose>
    </include>
  </world>
</sdf>
"""


def main():
    params_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_PARAMS
    p = yaml.safe_load(params_path.read_text())
    model_dir = params_path.parent
    sdf, s = build(p)
    (model_dir / "model.sdf").write_text(sdf)
    (model_dir / "model.config").write_text(model_config(p["name"]))
    worlds = SIM_DIR / "worlds"
    worlds.mkdir(exist_ok=True)
    (worlds / "indoor.sdf").write_text(world_sdf(p, s["spawn_z"]))

    print(f"model:  {model_dir / 'model.sdf'}")
    print(f"world:  {worlds / 'indoor.sdf'}")
    print(f"khối lượng tổng      {s['total_mass_kg']:.3f} kg")
    print(f"tâm khối (thân)      {[round(v, 4) for v in s['base_com_m']]} m")
    print(f"Ixx Iyy Izz (thân)   {[round(v, 5) for v in s['base_inertia_diag']]} kg·m²")
    print(f"k_F                  {s['k_f']:.4g} N/(rad/s)²")
    print(f"ω hover              {s['omega_hover']:.1f} rad/s ({100 * s['hover_fraction_of_max']:.1f}% ω_max)")
    for m in s["motors"]:
        print(f"M{m['idx']} {m['corner']} {m['spin']:>3}  x={m['x']:+.3f} y={m['y']:+.3f}")


if __name__ == "__main__":
    main()
