"""
Environment check for the robo_arm_mjcf project.

Run from the repo root:  python scripts/verify_mujoco.py

Why this replaces the earlier version: The `mujoco` pip wheel does not ship
example models such as humanoid.xml, so loading them from site-packages fails.
This script defines its models inline, so it has no file dependencies.

Checks (exit code 0 only if all pass):
  1. numpy and mujoco import; versions are printed.
  2. State stays finite.
  3. A box dropped on a plane comes to rest at its half-height.
  4. An undamped pendulum conserves total energy within a stated tolerance.
  5. Two identical runs give bit-identical results (determinism on this machine).
"""
import sys
from pathlib import Path

# Scripts run as `python scripts/x.py` only see scripts/ on sys.path, so add the
# repo root before importing any project modules (none are imported yet).
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import numpy as np
import mujoco

BOX_MJCF = """
<mujoco model = "box_drop">
  <option timestep = "0.002" gravity = "0 0 -9.81"/>
  <worldbody>
    <geom name = "floor" type = "plane" size = "1 1 0.1"/>
    <body name = "box" pos = "0 0 0.3">
      <freejoint name = "box_free"/>
      <geom name = "box_geom" type = "box" size = "0.025 0.025 0.025" mass = "0.02"/>
    </body>
  </worldbody>
</mujoco>
"""

PENDULUM_MJCF = """
<mujoco model = "pendulum">
  <option timestep = "0.002" gravity = "0 0 -9.81">
    <flag energy = "enable"/>
  </option>
  <worldbody>
    <body name = "rod_body" pos = "0 0 1">
      <joint name = "hinge" type = "hinge" axis = "0 1 0" damping = "0"/>
      <geom name = "rod" type = "capsule" fromto = "0 0 0 0.2 0 0" size = "0.005" mass = "0.05"/>
    </body>
  </worldbody>
</mujoco>
"""

N_STEPS = 1000            # 2.0 s of simulated time at dt = 0.002 s
BOX_HALF_HEIGHT_M = 0.025
REST_TOL_M = 2e-3         # box resting-height tolerance
ENERGY_TOL_FRAC = 0.01    # pendulum relative energy drift tolerance
PENDULUM_START_RAD = 0.8

def simulate_box():
    model = mujoco.MjModel.from_xml_string(BOX_MJCF)
    data = mujoco.MjData(model)
    for _ in range(N_STEPS):
        mujoco.mj_step(model, data)
    return model, data

def simulate_pendulum():
    model = mujoco.MjModel.from_xml_string(PENDULUM_MJCF)
    data = mujoco.MjData(model)
    data.qpos[model.joint("hinge").qposadr[0]] = PENDULUM_START_RAD
    mujoco.mj_forward(model, data)  # fills data.energy for the initial state
    e_start = float(data.energy[0] + data.energy[1])
    for _ in range(N_STEPS):
        mujoco.mj_step(model, data)
    e_end = float(data.energy[0] + data.energy[1])
    return model, data, e_start, e_end

def report(ok, label, detail = ""):
    print(f"[{'PASS' if ok else 'FAIL'}] {label}{(' - ' + detail) if detail else ''}")
    return ok

def main():
    print("--- Version verification ---")
    print(f"Python:  {sys.version.split()[0]}")
    print(f"NumPy:   {np.__version__}")
    print(f"MuJoCo:  {mujoco.__version__}")
    print("----------------------------")

    all_ok = True

    box_model, box_data = simulate_box()
    pend_model, pend_data, e0, e1 = simulate_pendulum()

    finite = bool(
        np.all(np.isfinite(box_data.qpos))
        and
        np.all(np.isfinite(box_data.qvel))
        and
        np.all(np.isfinite(pend_data.qpos))
        and
        np.all(np.isfinite(pend_data.qvel))
    )
    all_ok &= report(finite, f"state finite after {N_STEPS} steps")

    box_z = float(box_data.qpos[box_model.joint("box_free").qposadr[0] + 2])
    all_ok &= report(
        abs(box_z - BOX_HALF_HEIGHT_M) < REST_TOL_M,
        "box rests on floor at half-height",
        f"z = {box_z * 1000:.2f} mm, expected {BOX_HALF_HEIGHT_M * 1000:.2f} mm +/- {REST_TOL_M * 1000:.0f} mm",
    )

    drift = abs(e1 - e0) / abs(e0) if e0 != 0 else abs(e1)
    all_ok &= report(
        drift < ENERGY_TOL_FRAC,
        "pendulum conserves energy",
        f"start {e0:.6f} J, end {e1:.6f} J, relative drift {drift:.2e} (limit {ENERGY_TOL_FRAC:.0e})",
    )

    # Determinism: repeat both simulations and require identical final states.
    _, box_data_2 = simulate_box()
    _, pend_data_2, _, _ = simulate_pendulum()
    det = bool(
        np.array_equal(box_data.qpos, box_data_2.qpos)
        and
        np.array_equal(pend_data.qpos, pend_data_2.qpos)
    )
    all_ok &= report(det, "two identical runs give identical final states")

    print("\nOVERALL:", "PASS" if all_ok else "FAIL")
    return 0 if all_ok else 1

if __name__ == "__main__":
    sys.exit(main())