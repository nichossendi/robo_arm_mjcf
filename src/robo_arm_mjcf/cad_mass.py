"""
Bodies, mass properties and meshes of the arm, from the CadQuery reference model (CAD-to-MuJoCo pipeline, stage 1).

The reference model stands in for the Fusion 360 master. This module groups its parts into the rigid bodies of the
simulation model and writes what the Fusion export will later write: a mass-property table per body
(`cad/mass_properties.csv`, requirement S-01), a table of the parts of each body and one STL mesh per part in its body
frame. `mjcf_build.py` reads only those files plus `cad/arm_parameters.csv`. It never imports CadQuery.

Frames. At the zero configuration (yaw 0, th2 = th3 = th4 = 0, roll 0, gripper closed) every body frame is the
`base_link` frame translated to the body's joint axis, so a body's geometry in its own frame is the placed solid moved
by minus the body origin. Masses: printed parts use the shell-model printed mass (1.2 mm skin, 25% infill, both
assumptions, `cad_params`) spread uniformly over the solid. Servos use the listed mass spread uniformly over their
outline envelope, bearings use `BEARING_MASS_G` (an assumption). Fasteners, horns, wires and the per-joint
hardware allowance are not in these masses.
"""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Dict, List, Tuple

import cadquery as cq

from . import cad_params as P
from . import cad_parts as C
from . import tool_params as TL
from .servos import CATALOGUE

BEARING_MASS_G = 26.5     # 6806-2RS: supplier listings give 25 g (SKF 61806-2RS1 as sold by qualitybearingsonline.ca) and 30 g
                          # (rounded to 0.01 kg, Fersa, Acorn). the search gives 26 to 27 g. It sits on the fixed base, so it
                          # does not enter any joint torque

# part -> purchased servo model (listed mass), everything else printed unless named bearing
SERVO_OF = {"yaw_servo": "MG996R", "shoulder_servo_L": "MG996R", "shoulder_servo_R": "MG996R",
            "elbow_servo": "MG996R", "wrist_servo": "MG90S", "roll_servo": "SG90", "gripper_servo": "MG90S"}
BEARINGS = ("bearing_lower", "bearing_upper")

# body -> (parent, joint, parts). Order is the order of the kinematic tree.
BODIES: Dict[str, Tuple[str, str, Tuple[str, ...]]] = {
    "base_link": ("", "", ("base", "yaw_servo", "bearing_lower", "bearing_upper")),
    "turret": ("base_link", "J1 yaw", ("turret", "shoulder_servo_L", "shoulder_servo_R")),
    "upper_arm": ("turret", "J2 shoulder", ("upper_arm", "elbow_servo")),
    "forearm": ("upper_arm", "J3 elbow", ("forearm", "wrist_servo")),
    "wrist": ("forearm", "J4 wrist pitch", ("wrist_bracket", "roll_servo")),
    "gripper": ("wrist", "J5 wrist roll", ("gripper_body", "gripper_servo", "pinion")),
    "finger_a": ("gripper", "finger A slide", ("finger_a",)),
    "finger_b": ("gripper", "finger B slide", ("finger_b",)),
}

MASS_COLUMNS = ["body", "mass_g", "com_x_mm", "com_y_mm", "com_z_mm",
                "ixx_gmm2", "iyy_gmm2", "izz_gmm2", "ixy_gmm2", "ixz_gmm2", "iyz_gmm2", "source"]
PART_COLUMNS = ["body", "part", "kind", "mass_g", "volume_mm3", "mesh"]

def body_origins() -> Dict[str, Tuple[float, float, float]]:
    """Joint axis position of each body in base_link at the zero configuration (mm)."""
    z0 = P.Z0
    arm = {"upper_arm": (0.0, 0.0, z0), "forearm": (P.L1, 0.0, z0), "wrist": (P.L1 + P.L2, 0.0, z0),
           "gripper": (P.L1 + P.L2, 0.0, z0), "finger_a": (P.L1 + P.L2, 0.0, z0), "finger_b": (P.L1 + P.L2, 0.0, z0)}
    return {"base_link": (0.0, 0.0, 0.0), "turret": (0.0, 0.0, 0.0), **arm}

def placed_parts() -> Dict[str, cq.Workplane]:
    """Every part in base_link at the zero configuration (gripper closed, tool along +x)."""
    out = dict(C.fixed_set())
    out.update(C.yaw_set(0.0, 0.0, 0.0, tool = True, roll_deg = 0.0, gap = TL.GRIP_CLOSED, phi_deg = 0.0))
    return out

def _move(wp: cq.Workplane, d: Tuple[float, float, float]) -> cq.Workplane:
    return cq.Workplane(obj = wp.val().translate(cq.Vector(*d)))

def part_record(name: str, wp: cq.Workplane) -> Dict[str, object]:
    """Mass (g), kind and uniform-density inertia about the part's own centre (g.mm2) for a placed part."""
    shape = wp.val()
    vol = float(shape.Volume())
    if name in SERVO_OF:
        kind, mass = "servo " + SERVO_OF[name], CATALOGUE[SERVO_OF[name]].mass_g
    elif name in BEARINGS:
        kind, mass = "bearing", BEARING_MASS_G
    else:
        kind, mass = "printed", C.printed_mass_g(wp)
    rho = mass / vol
    c = shape.Center()
    inertia = [[rho * v for v in row] for row in cq.Shape.matrixOfInertia(shape)]
    return {"name": name, "kind": kind, "mass_g": mass, "volume_mm3": vol, "centre": (c.x, c.y, c.z), "inertia": inertia}

def body_properties(records: Dict[str, Dict[str, object]], parts: Tuple[str, ...],
                    origin: Tuple[float, float, float]) -> Dict[str, object]:
    """Combine part records into one body: mass, centre in the body frame, inertia about the centre (parallel axes)."""
    m = sum(records[p]["mass_g"] for p in parts)
    com = [sum(records[p]["mass_g"] * (records[p]["centre"][i] - origin[i]) for p in parts) / m for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p in parts:
        r = records[p]
        d = [r["centre"][i] - origin[i] - com[i] for i in range(3)]
        d2 = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += r["inertia"][i][j] + r["mass_g"] * ((d2 if i == j else 0.0) - d[i] * d[j])
    return {"mass_g": m, "com": com, "inertia": I}

def mass_table() -> Tuple[List[Dict[str, object]], List[Dict[str, object]], Dict[str, cq.Workplane]]:
    """(body rows, part rows, body-frame solids by part) from the reference model."""
    placed = placed_parts()
    origins = body_origins()
    records = {n: part_record(n, wp) for n, wp in placed.items()}
    body_rows, part_rows, local = [], [], {}
    for body, (_, _, parts) in BODIES.items():
        bp = body_properties(records, parts, origins[body])
        I = bp["inertia"]
        body_rows.append({"body": body, "mass_g": f"{bp['mass_g']:.4f}",
                          "com_x_mm": f"{bp['com'][0]:.4f}", "com_y_mm": f"{bp['com'][1]:.4f}", "com_z_mm": f"{bp['com'][2]:.4f}",
                          "ixx_gmm2": f"{I[0][0]:.1f}", "iyy_gmm2": f"{I[1][1]:.1f}", "izz_gmm2": f"{I[2][2]:.1f}",
                          "ixy_gmm2": f"{I[0][1]:.1f}", "ixz_gmm2": f"{I[0][2]:.1f}", "iyz_gmm2": f"{I[1][2]:.1f}",
                          "source": "CadQuery reference model (shell-model printed mass, listed servo mass)"})
        for p in parts:
            r = records[p]
            part_rows.append({"body": body, "part": p, "kind": r["kind"], "mass_g": f"{r['mass_g']:.4f}",
                              "volume_mm3": f"{r['volume_mm3']:.1f}", "mesh": f"{body}__{p}.stl"})
            local[p] = _move(placed[p], tuple(-v for v in origins[body]))
    return body_rows, part_rows, local

def write_tables(directory: Path, mesh_dir: Path, tolerance: float = 0.05) -> Tuple[Path, Path]:
    """Write mass_properties.csv, mass_properties_parts.csv and one STL per part in its body frame."""
    body_rows, part_rows, local = mass_table()
    directory.mkdir(parents = True, exist_ok = True)
    mesh_dir.mkdir(parents = True, exist_ok = True)
    mp, pp = directory / "mass_properties.csv", directory / "mass_properties_parts.csv"
    for path, cols, rows in ((mp, MASS_COLUMNS, body_rows), (pp, PART_COLUMNS, part_rows)):
        with open(path, "w", newline = "", encoding = "utf-8") as f:
            w = csv.DictWriter(f, fieldnames = cols)
            w.writeheader()
            w.writerows(rows)
    for row in part_rows:
        cq.exporters.export(local[row["part"]], str(mesh_dir / row["mesh"]), tolerance = tolerance, angularTolerance = 0.1)
    return mp, pp

def cad_com_and_mass(yaw_deg: float, th2_deg: float, th3_deg: float, phi_deg: float, roll_deg: float = 0.0,
                     gap: float = None, payload_g: float = 0.0, payload_at_tcp: bool = True) -> Tuple[float, Tuple[float, float, float]]:
    """
    Total mass (g) and centre (mm, base_link) of the arm with every solid placed at a pose by the CAD model.

    Independent of the MuJoCo model: it places the solids with `cad_parts.yaw_set` and weights their own centres by
    their own masses. The payload is a point mass at the TCP.
    """
    placed = dict(C.fixed_set())
    placed.update(C.yaw_set(yaw_deg, th2_deg, th3_deg, tool = True, roll_deg = roll_deg, gap = gap, phi_deg = phi_deg))
    tot, acc = 0.0, [0.0, 0.0, 0.0]
    for n, wp in placed.items():
        r = part_record(n, wp)
        tot += r["mass_g"]
        for i in range(3):
            acc[i] += r["mass_g"] * r["centre"][i]
    if payload_g:
        import math
        psi = math.radians(th2_deg + th3_deg)
        ph = math.radians(phi_deg)
        r0 = P.L1 * math.cos(math.radians(th2_deg)) + P.L2 * math.cos(psi) + P.L3 * math.cos(ph)
        z0 = P.Z0 + P.L1 * math.sin(math.radians(th2_deg)) + P.L2 * math.sin(psi) + P.L3 * math.sin(ph)
        y = math.radians(yaw_deg)
        pos = (r0 * math.cos(y), r0 * math.sin(y), z0)
        tot += payload_g
        for i in range(3):
            acc[i] += payload_g * pos[i]
    return tot, tuple(a / tot for a in acc)