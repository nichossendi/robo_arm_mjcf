"""
Generate the MuJoCo model (MJCF) of the arm from the CAD exports (CAD-to-MuJoCo pipeline, stage 2).

Inputs, all plain files so that the Fusion 360 export can replace the reference model without touching this module:
  cad/mass_properties.csv        mass, centre and inertia per body (body frame, g and mm)
  cad/mass_properties_parts.csv  which STL mesh belongs to which body
  cad/arm_parameters.csv         lengths, joint ranges, pad geometry, servo limits
  sim/meshes/*.stl               one mesh per part in its body frame (mm)
Output: sim/robo_arm.xml (SI units: metres, kilograms).

The model is the open kinematic tree  base_link > turret (J1) > upper_arm (J2) > forearm (J3) > wrist (J4) >
gripper (J5) > finger_a, finger_b (slides, coupled by an equality constraint). `base_link` is the mounting-face frame
of requirement M-02: origin on the J1 axis in the underside of the base plate, +z up, no joint above it, so a parent can
be attached without editing the arm.

At the zero configuration every body frame has the orientation of base_link. Joints J2, J3 and J4 turn about -y so that
a positive angle raises the link (th2 is the elevation of the upper arm, the forearm elevation is th2 + th3 and the tool
angle is th2 + th3 + th4, as in `kinematics.py`).

The actuators are placeholders: position actuators with the servo's usable torque as force limit and a stiffness of
usable torque per saturation error. They are replaced with the servo model (quantisation, deadband, backlash,
latency). Only the finger pads collide.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

from . import arm_parameters as AP
from . import kinematics as K

G = 9.81
JOINTS: List[Tuple[str, str, str, str, Tuple[int, int, int]]] = [
    # joint name, body, parameter prefix, torque parameter, axis
    ("J1_yaw", "turret", "j1", "torque_j1", (0, 0, 1)),
    ("J2_shoulder", "upper_arm", "j2", "torque_j2", (0, -1, 0)),
    ("J3_elbow", "forearm", "j3", "torque_j3", (0, -1, 0)),
    ("J4_wrist_pitch", "wrist", "j4", "torque_j4", (0, -1, 0)),
    ("J5_wrist_roll", "gripper", "j5", "torque_j5", (1, 0, 0)),
]
COLORS = {"base_link": "0.75 0.75 0.78 1", "turret": "0.35 0.55 0.75 1", "upper_arm": "0.35 0.7 0.35 1",
          "forearm": "0.9 0.45 0.45 1", "wrist": "0.45 0.75 0.75 1", "gripper": "0.45 0.75 0.75 1",
          "finger_a": "0.8 0.5 0.25 1", "finger_b": "0.8 0.5 0.25 1"}
SERVO_RGBA = "0.2 0.2 0.2 1"
HOME_TCP = (150.0, 0.0, 75.0)     # home pose: tool down above the middle between the pick and place areas
READY_TCP = (150.0, 0.0, 150.0)   # ready pose: the tool 50 mm above the 100 mm obstacles of family S2 (start, now a spare keyframe)
# Stow pose: the arm folded back over its base, where an episode starts and the overhead camera takes its image. Found by a
# search over the joint windows for poses with no arm pixel in the camera's view of the work area (80 to 220 mm, +-160 mm, up to 110 mm
# high) and no contact between parts other than the base and the turret, which overlap by design. Joint angles in degrees.
STOW_DEG = (0.0, 112.3729, -107.905, -112.056, 0.0)

def read_table(path: Path) -> List[Dict[str, str]]:
    with open(path, newline = "", encoding = "utf-8") as f:
        return list(csv.DictReader(f))

def home_angles(par: Dict[str, float], tcp: Tuple[float, float, float] = HOME_TCP) -> Tuple[float, float, float, float]:
    """(yaw, th2, th3, th4) in degrees of the home pose (or of `tcp`, tool down)."""
    r, y, z = tcp
    th2, th3, th4, ok = K.ik_planar(math.hypot(r, y), z, -math.pi / 2, par["L1"], par["L2"], par["L3"], par["z0"])
    if not bool(ok):
        raise ValueError("home pose unreachable")
    return (math.degrees(math.atan2(y, r)), float(np.degrees(th2)), float(np.degrees(th3)), float(np.degrees(th4)))

def _f(x: float) -> str:
    return f"{x:.9g}"

def _r(deg: float) -> str:
    """Degrees written as radians (keyframe qpos and actuator ctrl are not converted by angle = \"degree\")."""
    return _f(math.radians(deg))

def build_xml(mass_csv: Path, parts_csv: Path, params_csv: Path) -> str:
    par = AP.read(params_csv)
    bodies = {r["body"]: r for r in read_table(mass_csv)}
    parts: Dict[str, List[Dict[str, str]]] = {}
    for r in read_table(parts_csv):
        parts.setdefault(r["body"], []).append(r)
    mm, gmm2 = 1e-3, 1e-9           # mm -> m;  g.mm2 -> kg.m2
    sat = math.radians(par["servo_sat_error"])

    def inertial(body: str) -> str:
        r = bodies[body]
        com = " ".join(_f(float(r[k]) * mm) for k in ("com_x_mm", "com_y_mm", "com_z_mm"))
        I = " ".join(_f(float(r[k]) * gmm2) for k in ("ixx_gmm2", "iyy_gmm2", "izz_gmm2", "ixy_gmm2", "ixz_gmm2", "iyz_gmm2"))
        return f'<inertial pos = "{com}" mass = "{_f(float(r["mass_g"]) * 1e-3)}" fullinertia = "{I}"/>'

    def geoms(body: str, ind: str) -> List[str]:
        out = []
        for p in parts[body]:
            name = p["mesh"][:-4]
            rgba = SERVO_RGBA if p["kind"].startswith("servo") or p["kind"] == "bearing" else COLORS[body]
            out.append(f'{ind}<geom name = "{p["part"]}_vis" type = "mesh" mesh = "{name}" rgba = "{rgba}" '
                       f'contype = "0" conaffinity = "0" group = "2" mass = "0"/>')
        return out

    def joint_line(name, axis, rng, ind, extra = ""):
        # viscous friction = A-14 x usable torque / no-load speed, armature = A-13
        key = {"J1_yaw": "j1", "J2_shoulder": "j2", "J3_elbow": "j3", "J4_wrist_pitch": "j4", "J5_wrist_roll": "j5"}[name]
        damp = par["servo_friction"] * par[f"torque_{key}"] / math.radians(par[f"speed_{key}"])
        return (f'{ind}<joint name = "{name}" type = "hinge" axis = "{axis[0]} {axis[1]} {axis[2]}" '
                f'range = "{_f(rng[0])} {_f(rng[1])}" limited = "true" damping = "{_f(damp)}" armature = "{_f(par["servo_armature"])}"{extra}/>')

    L1, L2, L3, z0 = (par[k] * mm for k in ("L1", "L2", "L3", "z0"))
    travel = par["finger_travel"] * mm
    pad_u0, pad_u1 = par["pad_u0"] * mm, par["pad_u1"] * mm
    pad_c_u, pad_h_u = (pad_u0 + pad_u1) / 2, (pad_u1 - pad_u0) / 2
    pad_c_y = (par["pad_y_inner"] + par["pad_y_outer"]) / 2 * mm
    pad_h_y = (par["pad_y_outer"] - par["pad_y_inner"]) / 2 * mm
    pad_h_w = par["pad_half_width"] * mm
    fr = par["pad_friction"]
    # The two racks share one pinion: its inertia and friction, in linear units, are split between them.
    rp = par["pinion_pitch_r"] * mm
    grip_arm = 0.5 * par["servo_armature"] / rp ** 2
    grip_damp = 0.5 * par["servo_friction"] * par["grip_force_max"] / (math.radians(par["speed_grip"]) * rp)

    X: List[str] = []
    a = X.append
    a('<mujoco model="robo_arm_mjcf">')
    a('  <!-- Generated by scripts/build_mjcf.py from cad/mass_properties.csv, cad/mass_properties_parts.csv, cad/arm_parameters.csv'
      ' and sim/meshes. Do not edit by hand. -->')
    a('  <compiler angle="degree" meshdir="meshes" inertiafromgeom="false" autolimits="false"/>')
    a(f'  <option gravity="0 0 -{G}" timestep="0.002" integrator="implicitfast"/>')
    a('  <asset>')
    for body in bodies:
        for p in parts[body]:
            a(f'    <mesh name="{p["mesh"][:-4]}" file="{p["mesh"]}" scale="0.001 0.001 0.001"/>')
    a('  </asset>')
    a('  <worldbody>')
    a('    <body name="base_link" pos="0 0 0">')
    a(f'      {inertial("base_link")}')
    a('      <site name="base_origin" pos="0 0 0" size="0.002"/>')
    a('\n'.join(geoms("base_link", "      ")))
    j = JOINTS[0]
    a(f'      <body name="turret" pos="0 0 0">')
    a(f'        {inertial("turret")}')
    a(joint_line(j[0], j[4], (par["j1_range_min"], par["j1_range_max"]), "        "))
    a('\n'.join(geoms("turret", "        ")))
    j = JOINTS[1]
    a(f'        <body name="upper_arm" pos="0 0 {_f(z0)}">')
    a(f'          {inertial("upper_arm")}')
    a(joint_line(j[0], j[4], (par["j2_range_min"], par["j2_range_max"]), "          "))
    a('\n'.join(geoms("upper_arm", "          ")))
    j = JOINTS[2]
    a(f'          <body name="forearm" pos="{_f(L1)} 0 0">')
    a(f'            {inertial("forearm")}')
    a(joint_line(j[0], j[4], (par["j3_range_min"], par["j3_range_max"]), "            "))
    a('\n'.join(geoms("forearm", "            ")))
    j = JOINTS[3]
    a(f'            <body name="wrist" pos="{_f(L2)} 0 0">')
    a(f'              {inertial("wrist")}')
    a(joint_line(j[0], j[4], (par["j4_range_min"], par["j4_range_max"]), "              "))
    a('\n'.join(geoms("wrist", "              ")))
    j = JOINTS[4]
    a('              <body name="gripper" pos="0 0 0">')
    a(f'                {inertial("gripper")}')
    a(joint_line(j[0], j[4], (par["j5_range_min"], par["j5_range_max"]), "                "))
    a('\n'.join(geoms("gripper", "                ")))
    a(f'                <site name="tcp" pos="{_f(L3)} 0 0" size="0.003"/>')
    for fname, sign in (("finger_a", 1), ("finger_b", -1)):
        a(f'                <body name="{fname}" pos="0 0 0">')
        a(f'                  {inertial(fname)}')
        a(f'                  <joint name="{fname}_slide" type="slide" axis="0 {sign} 0" range="0 {_f(travel)}" limited="true" '
          f'damping="{_f(grip_damp)}" armature="{_f(grip_arm)}"/>')
        a('\n'.join(geoms(fname, "                  ")))
        a(f'                  <geom name="{fname}_pad" type="box" pos="{_f(pad_c_u)} {_f(sign * pad_c_y)} 0" '
          f'size="{_f(pad_h_u)} {_f(pad_h_y)} {_f(pad_h_w)}" friction="{_f(fr)} 0.005 0.0001" contype="1" conaffinity="1" '
          f'group="3" rgba="0.9 0.6 0.2 0.5" mass="0"/>')
        a('                </body>')
    a('              </body>')   # gripper
    a('            </body>')     # wrist
    a('          </body>')       # forearm
    a('        </body>')         # upper_arm
    a('      </body>')           # turret
    a('    </body>')             # base_link
    a('  </worldbody>')
    a('  <equality>')
    a('    <joint name="fingers_coupled" joint1="finger_a_slide" joint2="finger_b_slide" polycoef="0 1 0 0 0"/>')
    a('  </equality>')
    a('  <actuator>')
    for name, _, pre, tq, _ in JOINTS:
        t = par[tq]
        kp = t / sat
        a(f'    <position name="{name}_servo" joint="{name}" kp="{_f(kp)}" kv="{_f(kp * 0.05)}" '
          f'ctrllimited="true" ctrlrange="{_f(math.radians(par[pre + "_range_min"]))} {_f(math.radians(par[pre + "_range_max"]))}" '
          f'forcelimited="true" forcerange="{_f(-t)} {_f(t)}"/>')
    # One actuator on finger A drives the coupled pair: the constraint makes q_b = q_a, so the force on the one
    # coordinate is the total rack force and each pad gets half of it.
    fmax = par["grip_force_max"]
    kp_g = fmax / (sat * par["pinion_pitch_r"] * mm)
    a(f'    <position name="gripper_servo" joint="finger_a_slide" kp="{_f(kp_g)}" kv="{_f(kp_g * 0.05)}" '
      f'ctrllimited="true" ctrlrange="0 {_f(travel)}" forcelimited="true" forcerange="{_f(-fmax)} {_f(fmax)}"/>')
    a('  </actuator>')
    a('  <sensor>')
    a('    <framepos name="tcp_pos" objtype="site" objname="tcp"/>')
    a('    <framequat name="tcp_quat" objtype="site" objname="tcp"/>')
    a('    <subtreecom name="arm_com" body="base_link"/>')
    a('  </sensor>')
    yaw, t2, t3, t4 = home_angles(par)
    a('  <!-- keyframe qpos and actuator ctrl are radians even with angle="degree"; only joint ranges are converted -->')
    a('  <keyframe>')
    a(f'    <key name="home" qpos="{_r(yaw)} {_r(t2)} {_r(t3)} {_r(t4)} 0 0 0" ctrl="{_r(yaw)} {_r(t2)} {_r(t3)} {_r(t4)} 0 0"/>')
    yaw, t2, t3, t4 = home_angles(par, READY_TCP)
    a(f'    <key name="ready" qpos="{_r(yaw)} {_r(t2)} {_r(t3)} {_r(t4)} 0 0 0" ctrl="{_r(yaw)} {_r(t2)} {_r(t3)} {_r(t4)} 0 0"/>')
    a(f'    <key name="stow" qpos="{" ".join(_r(v) for v in STOW_DEG)} 0 0" ctrl="{" ".join(_r(v) for v in STOW_DEG)} 0"/>')
    a('  </keyframe>')
    a('</mujoco>')
    return "\n".join(X) + "\n"

def write_model(root: Path) -> Path:
    xml = build_xml(root / "cad" / "mass_properties.csv", root / "cad" / "mass_properties_parts.csv", root / "cad" / "arm_parameters.csv")
    out = root / "sim" / "robo_arm.xml"
    out.parent.mkdir(parents = True, exist_ok = True)
    out.write_text(xml, encoding = "utf-8")
    return out