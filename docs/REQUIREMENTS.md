# REQUIREMENTS

Status: **DRAFT v0.1.** Numbers marked *initial target* are revised after the torque and workspace analysis. Every revision is recorded in the change log at the end. Requirements are written so each can be verified by a test, a measurement or an inspection.

## 1. Purpose and scope

Design a 3D-printable, hobby-servo, 5-DoF pick-and-place arm with a parallel gripper. Build a reproducible pipeline from the Fusion 360 CAD model to a MuJoCo simulation, model the servo non-idealities and evaluate pick-and-place with planning and simulated perception on seeded scenarios. All results are simulation results. No hardware validation is claimed.

## 2. Out of scope

- Mobile base (separate later project). Only the mount interface and base-frame provisions in section 5 are in scope.
- Learning-based control (RL, imitation learning).
- Tactile sensing and force feedback.
- Real hardware experiments. A build decision is made after the simulation phase, documented in `docs/BUILD_DECISION.md`.
- ROS 2. It is an optional module only.

## 3. Task definition

Frame convention: right-handed, +z up, +x forward from the arm base, +y left. `base_link` origin is at the centre of the mounting face (section 5). Code and simulation use SI units (m, kg, s, rad). CAD uses mm.

| Item | Definition | Status |
|---|---|---|
| Object O1 | Cube, 30 mm side, 20 g | initial target |
| Pick area | 80 mm x 80 mm square, centred at x = 180 mm, y = -90 mm | initial target |
| Place area | 80 mm x 80 mm square, centred at x = 180 mm, y = +90 mm | initial target |
| Object pose sampling | Position uniform in the pick area, yaw uniform in [0, 90 degrees) | fixed by protocol |
| Target sampling | Target centre uniform in the place area | fixed by protocol |
| Farthest point from base axis | About 255 mm (corner of the pick or place area) | derived |
| Payload | 50 g at the gripper (object plus margin) | initial target |
| Episode time limit | 30 s simulated time | fixed by protocol |

## 4. Requirements

Verification status values: `not started`, `in progress`, `verified`, `failed`, `waived (reason)`.

### 4.1 Functional (F)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| F-01 | The arm has 5 revolute degrees of freedom plus 1 gripper actuator (6 servos in total). | Inspection of CAD and URDF | 4 | not started |
| F-02 | At least 95% of 10,000 uniformly sampled points in the pick and place areas, at object-centre height, are reachable by inverse kinematics within joint limits. | Reachability script on the CAD-derived kinematics | 2, 7 | not started |
| F-03 | At the worst-case pose carrying the payload, static joint torque is at most 1/1.5 of the derated servo torque of every joint (safety factor 1.5). Derated torque is defined by assumption A-01 in `PROTOCOL.md`. | Static torque script, results table | 2 | not started |
| F-04 | The gripper opens to at least 40 mm and holds O1 under contact-based simulation. | Gripper test in simulation | 4, 10 | not started |

### 4.2 Printability (P)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| P-01 | Every printed part fits in a 170 x 170 x 170 mm bounding box. The assumed print bed is 180 x 180 mm until the real bed is measured. | Bounding-box check script on exported STLs | 3, 4 | not started |
| P-02 | Structural wall thickness is at least 2.0 mm. | CAD measurement and inspection | 3, 4 | not started |
| P-03 | Parts are printable in PLA or PETG. Overhangs steeper than 45 degrees are listed and either avoided or flagged as needing support. | Inspection, list in `cad/PRINT_NOTES.md` | 3, 4 | not started |
| P-04 | Servo pockets and horn interfaces are dimensioned from public datasheets or the measured servo, with the source recorded. Initial clearance is 0.3 mm, to be calibrated with a test coupon. | Dimension table with sources | 3, 4 | not started |
| P-05 | Fasteners are limited to a short list of common sizes (M3 and M4 assumed, availability to be confirmed before the build decision). | Fastener list in `cad/PRINT_NOTES.md` | 4 | not started |

### 4.3 Mount interface and base-frame provisions (M)

These provisions let the same arm be mounted on a mobile base in a later project.

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| M-01 | The arm base is a plate of at least 100 x 100 mm and at least 6 mm thick, with four M4 clearance holes (4.5 mm diameter) on an 80 mm x 80 mm square pattern centred on the joint-1 axis. | CAD inspection | 4 | not started |
| M-02 | `base_link` is a separate frame in the URDF and MJCF, origin at the centre of the mounting face, +z along the joint-1 axis, so the arm can be attached to a moving parent without editing the arm model. | Export test | 5 | not started |
| M-03 | Arm mass and centre of mass (relative to `base_link`) are reported for the home pose and for the pose at maximum reach carrying the payload, in `docs/ARM_MASS_PROPERTIES.md`. | Generated from CAD and checked against the simulation model | 5 | not started |
| M-04 | A cable exit slot or routing path is modelled in the base. | CAD inspection | 4 | not started |

### 4.4 Simulation (S)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| S-01 | The MJCF/URDF is generated by a script from CAD exports (STL meshes plus a parameter table), not hand-edited. Per-body mass agrees with the Fusion report within 5%, total mass within 2%, and each centre of mass within 2 mm. | Automated test comparing against `cad/mass_properties.csv` | 5 | not started |
| S-02 | Forward kinematics in simulation agrees with the analytic forward kinematics within 0.5 mm for 100 random joint configurations. | Unit test | 6 | not started |
| S-03 | The servo model implements the parameters in the assumption register (torque limit, speed limit, deadband, quantisation, backlash, latency). Each parameter can be switched off independently. | Unit tests per parameter | 6 | not started |
| S-04 | Physics timestep is 2 ms (500 Hz). The servo command update is 20 ms (50 Hz), matching a standard hobby-servo PWM frame. | Config inspection | 6 | not started |
| S-05 | Benchmark runs are headless and need no viewer. The viewer is only for demonstrations. | Run on a machine session without a display | 11 | not started |
| S-06 | Perception works from rendered camera images (an overhead RGB or RGB-D camera). Ground-truth pose is used only in the ablation named in `PROTOCOL.md`. | Code inspection and ablation run | 9 | not started |
| S-07 | The environment is Python 3.10, MuJoCo 3.16.0, NumPy 2.2.6 on macOS Apple silicon, CPU only. | `scripts/verify_mujoco.py` and `requirements.txt` | 1 | verified (2026-10-20, author's machine: Python 3.10.22, NumPy 2.2.6, MuJoCo 3.16.0) |

### 4.5 Reproducibility (R)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| R-01 | Each reported result is produced by one documented command in `REPRODUCING.md`. | Run the commands on a clean checkout | 14 | not started |
| R-02 | The same seed, configuration and software versions give identical episode outcomes on the same machine. | Determinism test (hash of final states) | 10 | not started |
| R-03 | Software versions are pinned in `requirements.txt`. | Fresh environment install | 1 | in progress |
| R-04 | Each episode writes one row to a results CSV, including seed, scenario family, configuration hash, outcome, failure category and timings. | Schema test | 10 | not started |
| R-05 | Tables and figures in the documents are generated from results files by script. No number is typed by hand. | Document audit at the end | 14 | not started |

### 4.6 Documentation and licensing (D, L)

| ID | Requirement | Day | Status |
|---|---|---|---|
| D-01 | `README.md`, `REQUIREMENTS.md`, `PROTOCOL.md`, `REPRODUCING.md` | 1, 14 | in progress |
| D-02 | `docs/DESIGN.md` (arm design and torque analysis), `docs/PIPELINE.md` (CAD to simulation), `docs/SERVO_MODEL.md` | 2 to 6 | not started |
| D-03 | `docs/RESULTS.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`, `docs/LIMITATIONS_ETHICS.md`, `docs/BUILD_DECISION.md` | 11 to 14 | not started |
| D-04 | Generated reports never overwrite hand-written documents. | all | in progress |
| L-01 | The arm is designed from scratch. No employer design or data is used. Third-party dimensions come from public datasheets, with the source recorded. | all | in progress |
| L-02 | Code and documents are released under PolyForm Noncommercial 1.0.0. CAD and STL files are released under CC BY-NC 4.0. Commercial use requires a separate licence from the author. | 1, 14 | in progress |

## 5. Hardware constraints (build phase, not needed for simulation)

| Item | Current knowledge |
|---|---|
| Printer | Available. Bed size unknown, 180 x 180 mm assumed. PLA and PETG available. |
| Servos | MG996R-class (large joints) and SG90-class (gripper, wrist roll) intended. |
| Controller | ESP32 available. Hardware PWM is enough for 6 servos. |
| Servo power | No supply yet. Servos must never be powered from the ESP32 or a laptop USB port. A separate regulated supply with common ground is required. See the build-decision document. |
| Tools | None beyond improvised. A multimeter is needed before any powered test. |
| Computer | MacBook Pro, Apple silicon. Simulation on CPU. |

## 6. Parameters to fix

Link lengths, joint limits, servo assignment per joint, derated torque, and the final pick and place area positions. Each becomes a row in `docs/DESIGN.md` and a change-log entry here.

## 7. Change log

| Date | Change | Reason |
|---|---|---|
| 2026-10-20 | v0.1 drafted | Start |