"""
Print the torque margin of the actuator candidates at the worst pose (far edge, 50 g payload), from the MuJoCo model.

    python scripts/actuator_options.py
"""

import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from robo_arm_mjcf import actuator_options as AO  # noqa: E402
from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import kinematics as K  # noqa: E402

def worst_pose_torques(payload_kg: float = 0.05):
    m = mujoco.MjModel.from_xml_path(str(REPO_ROOT / "sim" / "robo_arm.xml"))
    d = mujoco.MjData(m)
    par = AP.read(REPO_ROOT / "cad" / "arm_parameters.csv")
    th = K.ik_planar(np.array([243.0]), np.array([15.0]), -math.pi / 2, par["L1"], par["L2"], par["L3"], par["z0"])
    d.qpos[1:4] = [th[0][0], th[1][0], th[2][0]]
    mujoco.mj_forward(m, d)
    jac = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jac, None, m.site("tcp").id)
    tau = d.qfrc_bias.copy() + jac.T @ np.array([0, 0, payload_kg * 9.81])
    return abs(tau[1]), abs(tau[2])

def main():
    t2, t3 = worst_pose_torques()
    print(f"static torque at the far edge, 50 g payload: J2 {t2:.3f} N.m, J3 {t3:.3f} N.m")
    print("utilisation = 1.5 x torque / (0.6 x stall torque at 6 V). The shoulder pair is two servos x 0.8")
    for derate in (0.6, 0.4):
        print(f"\nderate A-01 = {derate}")
        for c in AO.CANDIDATES:
            u = AO.utilisation(c, t2, t3, derate)
            print(f"  {c.name:8s} usable {c.usable_nm(derate):.3f} N.m  shoulder pair {u['shoulder_pair']:.2f}  "
                  f"shoulder single {u['shoulder_single']:.2f}  elbow {u['elbow']:.2f}")

if __name__ == "__main__":
    main()