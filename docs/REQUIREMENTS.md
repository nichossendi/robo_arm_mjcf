# REQUIREMENTS

Status: **v0.17** The area positions, actuation topology and arm dimensions were fixed on 26/10/2026 from the analysis in `docs/DESIGN.md`. Every revision is recorded in the change log at the end. Numbers still marked *initial target* have not been revised. Requirements are written so each can be verified by a test, a measurement or an inspection.

## 1. Purpose and scope

Design a 3D-printable, hobby-servo, 5-DoF pick-and-place arm with a parallel gripper. Build a reproducible pipeline from the Fusion 360 CAD model to a MuJoCo simulation, model the servo non-idealities and evaluate pick-and-place with planning and simulated perception on seeded scenarios. All results are simulation results. No hardware validation is claimed.

## 2. Out of scope

- Mobile base (separate later project). Only the mount interface and base-frame provisions in section 5 are in scope.
- Learning-based control (RL, imitation learning).
- Tactile sensing and force feedback.
- Real hardware experiments. A build decision is made after the simulation phase, documented in `docs/BUILD_DECISION.md`.
- ROS 2. It is an optional module.

## 3. Task definition

Frame convention: right-handed, +z up, +x forward from the arm base, +y left. `base_link` origin is at the centre of the mounting face (section 5). Code and simulation use SI units (m, kg, s, rad). CAD uses mm.

| Item | Definition | Status |
|---|---|---|
| Object O1 | Cube, 30 mm side, 20 g | initial target |
| Pick area | 80 mm x 80 mm square, centred at x = 150 mm, y = -90 mm | fixed (was x = 180 mm) |
| Place area | 80 mm x 80 mm square, centred at x = 150 mm, y = +90 mm | fixed (was x = 180 mm) |
| Object pose sampling | Position uniform in the pick area, yaw uniform in [0, 90 degrees) | fixed by protocol |
| Target sampling | Target centre uniform in the place area | fixed by protocol |
| Farthest point from base axis | About 230 mm (corner of the pick or place area), nearest about 121 mm | derived |
| Base-yaw range needed | 99.5 degrees (limit 110 degrees, see F-05) | derived |
| Payload | 50 g at the gripper (object plus margin) | initial target |
| Episode time limit | 30 s simulated time | fixed by protocol |

## 4. Requirements

Verification status values: `not started`, `in progress`, `verified`, `failed`, `waived (reason)`.

### 4.1 Functional (F)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| F-01 | The arm has 5 revolute degrees of freedom plus 1 gripper actuator. The shoulder joint (J2) is driven by two MG996R servos, so 7 servos are used in total: 4 MG996R (J1 yaw, J2 twice, J3 elbow), 2 MG90S (J4 wrist pitch, gripper) and 1 SG90 (J5 wrist roll). | Inspection of CAD and URDF | 4 | CAD reference model: seven servos placed (4 MG996R at J1, J2 twice and J3, MG90S at J4 and on the gripper, SG90 at J5). MJCF inspection: 5 hinge joints, 2 coupled finger slides, 6 actuators |
| F-02 | At least 95% of 10,000 uniformly sampled points in the pick and place areas are reachable by inverse kinematics within joint limits, with the tool pointing down, at both object-centre height (15 mm) and approach height (75 mm). | Reachability script on the CAD-derived kinematics (`scripts/check_design.py`) | 2, 7 | design stage: verified 26/10/2026 (100.00% at both heights, seed 12345), to be repeated on the CAD dimensions: repeated with the generated model's 110 degree joint windows and a random object yaw (`ik.ArmKinematics`, `docs/TRAJECTORIES.md`): 100.00% at both heights (10,050 points each). |
| F-03 | At the worst-case pose carrying the payload, static joint torque is at most 1/1.5 of the derated servo torque of every joint (safety factor 1.5), at 6.0 V. Derated torque is defined by assumption A-01 in `docs/PROTOCOL.md`. For the two-servo shoulder, the available torque is the sum of the two servos times the load-sharing efficiency of assumption A-11. The result is also reported at the ends of the A-01 range and at 4.8 V. A failure in those cases is reported, not waived. | Static torque script, results table | 2 | design stage: met at nominal (shoulder utilisation 0.634, limit 1.0), at derate 0.4 it is 0.951, in the combined weak, 4.8 V, 30% heavier case it is 1.317 and fails. With the CAD reference-model masses of the links and tool: 0.596, 0.894 and 1.227 (the combined case still fails), to be repeated with the Fusion 360 masses on |
| F-04 | The gripper opens to at least 50 mm and holds O1 under contact-based simulation. (46.5 mm is needed for a 20 degree yaw error and 4 mm lateral error each side, see `docs/DESIGN.md`.) | Gripper test in simulation | 4, 10 | design stage: opening 20 to 52.6 mm (rack and pinion, `docs/CAD_SPEC.md` section 13.5), grip force 4.57 N per finger against 0.79 N needed. The servo model alone puts the tool 3.6 mm (95th percentile, 4.3 mm largest) from the plan along the jaw axis with a gravity feed-forward and 6.3 mm (7.0 mm) without it. The 52.6 mm opening leaves about 7 mm each side at a 20 degree yaw error (`docs/DESIGN.md` section 13), so the perception error has to stay inside the remainder. (`docs/INTEGRATION.md`): **met in simulation.** The pads are 52.6 mm apart open (20.0 mm closed). Under contact the cube is held by friction and placed in every C0 and A2 episode on the 150 development seeds of S1 and S2. With an error injected along the jaw axis (6 seeds per cell) every episode succeeds up to 4 mm at yaw errors from -20 to +20 degrees and the tolerance is smaller on the positive side than on the negative (at +7 mm 27 of 30 succeed, at +10 mm 12 of 30, at -10 mm 30 of 30), 2 to 3 mm less than the static pad clearance allows, which is of the order of the servo error. The cause of the asymmetry was not isolated. Development seeds and injected errors only. |
| F-05 | The base-yaw servo (J1) covers the yaw range of the pick and place areas, 99.5 degrees, within 110 degrees: the servo travel assumed in the design (120 degrees) minus a 10 degree margin. | `scripts/check_design.py` now, measured servo travel on the build | 2, 4 | design stage: met (99.5 against 110 degrees). Open until the real travel is measured |
| F-06 | The base turret rotates on a bearing (thrust and radial) so that the weight and tipping moment of the arm do not act on the J1 servo output shaft. | CAD inspection | 3, 4 | reference model: met with two 6806-2RS deep-groove bearings 12 mm apart (tipping moment 0.438 N.m at the worst pose, 36 N radial per bearing. The yaw servo drives the turret through its horn only). A single thrust bearing was rejected because it would pass 0.331 N.m to the servo (`docs/DESIGN.md` section 8). Bearings not yet confirmed to be obtainable. Fusion 360 master not built |
| F-07 | At the grasp height (tool centre 15 mm above the table, tool pointing down) the fingertips are at least 3 mm above the table and the gripper body at least 5 mm above the top of O1, at every grasp pose. | `scripts/build_cad.py` (tool stack and the 3D sweep over the task poses) | 4 | reference model: met (fingertips 5.0 mm above the table at all ten grasp poses, gripper body 6.2 mm above the object top): Not met without compensation in simulation. The tool is 8 mm lower than planned at the grasp pose at the nominal position-loop stiffness (A-15), against the 2 mm allowed (fingertips 5.0 mm up, 3.0 mm required). With a gravity feed-forward 6.5% of grasps are still more than 2 mm low (`docs/TRAJECTORIES.md`). Open until A-15 is measured. (`docs/INTEGRATION.md`): the static pose meets both clearances (pads 5.0 mm above the table, gripper body 6.2 mm from the cube), but **in the dynamic episodes the pads are below 3 mm above the table before the fingers close in 17.2 % of 1,050 grasps** (minimum 1.86 mm, median 3.88 mm): not met under the servo model. No episode failed because of it (the table contact of a pad is allowed by criterion 5). |

### 4.2 Printability (P)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| P-01 | Every printed part fits in a 170 x 170 x 170 mm bounding box, in some print orientation: a part longer than 170 mm along an axis passes if it fits a 170 mm square footprint after rotation about the vertical print axis and is no taller than 170 mm. Parts will be made by a third-party print service that has not been chosen yet, so the bed size is unknown and 180 x 180 mm is assumed. The assumption stands until a service is chosen. This limit is then checked against its stated build volume and changed if that is smaller. | Bounding-box check script on exported STLs (`scripts/build_cad.py`) | 3, 4 | reference model: met (upper arm 176 mm axis-aligned prints rotated 45 degrees in a 136.1 mm footprint, forearm 170 mm in 131.7 mm, base and turret fit directly). Fusion 360 export not yet checked |
| P-02 | Structural wall thickness is at least 2.0 mm. | CAD measurement and inspection | 3, 4 | reference model: met. The thinnest sections are the 2.0 mm above the blind pilot holes in the deck, the 2.2 mm floor under the cheek nut pockets, the 2.4 mm web between the cable slot and the servo opening in the base plate and the 3 mm turret spigot wall |
| P-03 | Parts are printable in PLA or PETG or another FDM material the print service offers (recorded in `cad/PRINT_NOTES.md`). Overhangs steeper than 45 degrees are listed and either avoided or flagged as needing support. | Inspection, list in `cad/PRINT_NOTES.md` | 3, 4 | in progress: `cad/PRINT_NOTES.md` gives the orientation and support needs of each part and lists the overhangs that were flagged and not avoided, not checked with a print service, which has not been chosen |
| P-04 | Servo pockets and horn interfaces are dimensioned from public datasheets or the measured servo, with the source recorded (`docs/CAD_SPEC.md` section 3, eleven MG996R values and ten micro servo values, section 10, are provisional until the servos are measured). Initial clearance is 0.3 mm, to be calibrated with a test coupon that is included in the first order to the print service. | Dimension table with sources | 3, 4 | in progress: dimension tables with sources and conflicts in `cad/PRINT_NOTES.md`, `docs/CAD_SPEC.md` and `docs/SERVO_SPECS.md`; the coupon is specified in `cad/PRINT_NOTES.md` and has not been printed, twenty-one values are provisional |
| P-05 | Fasteners are limited to a short list of common sizes (M3 and M4 assumed, availability to be confirmed before the build decision). | Fastener list in `cad/PRINT_NOTES.md` | 4 | in progress: a provisional list (M4 and M2) is in `cad/PRINT_NOTES.md`, availability is not confirmed and is a Stage 1 item of `docs/BUILD_DECISION.md` |
| P-06 | Under the dynamic load (twice the static load of the worst task pose), the notch stress of the printed link plates and turret cheeks, averaged over a 0.5 mm radius (Theory of Critical Distances), is at most the fatigue allowable of 3 MPa (10% of an assumed printed tensile strength of 30 MPa, endurance at 2 million cycles) with a margin of at least 1.5. | `scripts/topology_study.py` (plane-stress model of the plates) | 3, 4 | reference model: met (upper arm margin 2.0 after the pocket wall was raised from 4 to 6 mm, forearm 2.5, cheek 7.8, `docs/TOPOLOGY_STUDY.md`). The allowable, the dynamic factor and the critical distance are assumptions until the material is tested |

### 4.3 Mount interface and base-frame provisions (M)

These provisions let the same arm be mounted on a mobile base in a later project.

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| M-01 | The arm base is a plate of at least 100 x 100 mm and at least 6 mm thick, with four M4 clearance holes (4.5 mm diameter) on an 80 mm x 80 mm square pattern centred on the joint-1 axis. | CAD inspection | 4 | reference model: met (100 x 100 x 6 mm plate, four 4.5 mm holes on 80 mm, `reports/cad_build.md`). Fusion 360 master not built |
| M-02 | `base_link` is a separate frame in the URDF and MJCF, origin at the centre of the mounting face, +z along the joint-1 axis, so the arm can be attached to a moving parent without editing the arm model. | Export test | 5 | met by the reference pipeline: `base_link` is the root body at the origin on the J1 axis in the underside of the base plate (mounting face), +z up, no joint above it (`tests/test_mjcf_pipeline.py`). URDF not generated, MJCF only |
| M-03 | Arm mass and centre of mass (relative to `base_link`) are reported for the home pose and for the pose at maximum reach carrying the payload, in `docs/ARM_MASS_PROPERTIES.md`. | Generated from CAD and checked against the simulation model | 5 | met for the reference model: `docs/ARM_MASS_PROPERTIES.md` (arm 528.3 g, home and maximum reach with the 50 g payload), checked against an independent CAD-side calculation (centre within 0.05 mm). Fusion masses replace them when the master exists |
| M-04 | A cable exit slot or routing path is modelled in the base. | CAD inspection | 4 | reference model: met (5 x 20 mm slot through the base plate behind the turret wire pass-through) |

### 4.4 Simulation (S)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| S-01 | The MJCF/URDF is generated by a script from CAD exports (STL meshes plus a parameter table), not hand-edited. Per-body mass agrees with the Fusion report within 5%, total mass within 2% and each centre of mass within 2 mm. | Automated test comparing against `cad/mass_properties.csv` | 5 | generator and comparison met (`scripts/build_mjcf.py`, `--fusion-csv` checks 5% per body, 2% total, 2 mm centre, with positive and negative controls in the tests). The comparison against a real Fusion report is pending the Fusion master |
| S-02 | Forward kinematics in simulation agrees with the analytic forward kinematics within 0.5 mm for 100 random joint configurations. | Unit test | 6 | met by the generated model: worst error well below 0.5 mm over 100 random configurations (`tests/test_mjcf_pipeline.py`) |
| S-03 | The servo model implements the parameters in the assumption register (torque limit, speed limit, deadband, quantisation, backlash, latency). Each parameter can be switched off independently. | Unit tests per parameter | 6 | met: `ServoBank` implements torque limit, speed limit, deadband, quantisation, backlash and latency, each switchable alone (`tests/test_servo_model.py`). The backlash is a reduced-order model (`docs/DESIGN.md` section 12) |
| S-04 | Physics timestep is 2 ms (500 Hz). The servo command update is 20 ms (50 Hz), matching a standard hobby-servo PWM frame. | Config inspection | 6 | met in `ServoBank`: 2 ms step, command read once per 20 ms frame (the XML sets only the step) |
| S-05 | Benchmark runs are headless and need no viewer. The viewer is only for demonstrations. | Run on a machine session without a display | 11 | met: the 7,500-episode benchmark ran headless in a cloud container with no display, rendering with software EGL (`scripts/run_benchmark.py`, `docs/BENCHMARK.md`) |
| S-06 | Perception works from rendered camera images (an overhead RGB or RGB-D camera). Ground-truth pose is used only in the ablation named in `docs/PROTOCOL.md`. | Code inspection and ablation run | 9 | met in simulation, development seeds: the cube pose and the obstacle positions come from a rendered overhead image (`src/robo_arm_mjcf/perception.py`). The true poses are read only for the A2 rows and for error statistics (`docs/PERCEPTION.md`). Nominal position error below 0.25 mm and yaw error below 1 degree. The calibration residual of A-09 dominates at k = 1 and k = 2 |
| S-07 | The environment is Python 3.10, MuJoCo 3.16.0, NumPy 2.2.6 on macOS Apple silicon, CPU only. | `scripts/verify_mujoco.py` and `requirements.txt` | 1 | verified (20/10/2026, MacBook Pro: Python 3.10.22, NumPy 2.2.6, MuJoCo 3.16.0) |

### 4.5 Reproducibility (R)

| ID | Requirement | Verification | Day | Status |
|---|---|---|---|---|
| R-01 | Each reported result is produced by one documented command in `REPRODUCING.md`. | Run the commands on a clean checkout | 14 | in progress: `REPRODUCING.md` gives one command per result. On a clean copy I ran the environment check, the design audit, the test suite and regenerated `docs/BENCHMARK.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md` and `docs/CALIBRATION_EXPERIMENT.md` byte-identically from the stored results. The long commands (planning, perception, integration, the one-at-a-time runs, the topology study, the CAD build) were not rerun and the held-out run cannot be repeated by design. Not yet run on a fresh environment on the author's machine |
| R-02 | The same seed, configuration and software versions give identical episode outcomes on the same machine. | Determinism test (hash of final states) | 10 | met in simulation: `tests/test_results.py` runs an episode with rendered perception twice and compares the SHA-256 of the executed joint trajectory, tool path and the cube's final state and every field of the results row except the timings, same machine and software only |
| R-03 | Software versions are pinned in `requirements.txt`. | Fresh environment install | 1 | in progress |
| R-04 | Each episode writes one row to a results CSV, including seed, scenario family, configuration hash, outcome, failure category and timings. | Schema test | 10 | met in simulation: `src/robo_arm_mjcf/results.py` defines the row (seed, family, configuration and its hash, outcome, failure category, metrics and timings) and `tests/test_results.py` checks the schema. `scripts/run_integration.py` writes `results/integration_dev.csv` |
| R-05 | Tables and figures in the documents are generated from results files by script. No number is typed by hand. | Document audit at the end | 14 | in progress: the benchmark, error analysis, sim-to-real and calibration tables are generated from results files. `scripts/audit_design_doc.py` checks 84 numbers of `docs/DESIGN.md` against the code, `scripts/audit_documents.py` checks that the figures in `docs/RESULTS.md`, `docs/BUILD_DECISION.md`, `docs/LIMITATIONS_ETHICS.md` and `docs/REPORT.md` appear in a generated document or are recomputed from the results files and lists the few that exist only in hand-written documents. `docs/REQUIREMENTS.md` itself and the older design documents were not audited and the audit does not check the sentences around the numbers |

### 4.6 Documentation and licensing (D, L)

| ID | Requirement | Day | Status |
|---|---|---|---|
| D-01 | `README.md`, `docs/REQUIREMENTS.md`, `docs/PROTOCOL.md`, `REPRODUCING.md` | 1, 14 | met: all four exist, `docs/REPORT.md` was added as the short project report |
| D-02 | `docs/DESIGN.md` (arm design and torque analysis; the CAD-to-simulation pipeline in section 11 and the servo model in section 12), `docs/CAD_SPEC.md`, `docs/FUSION_GUIDE.md`, `docs/TOPOLOGY_STUDY.md`, `docs/ACTUATORS.md`, `docs/ARM_MASS_PROPERTIES.md` | 2 to 6 | met, with a change of list: the separate `docs/PIPELINE.md` and `docs/SERVO_MODEL.md` named in v0.1 were never written, their content is in `docs/DESIGN.md` sections 11 and 12 and `docs/ACTUATORS.md` and the list now names the files that exist. The Fusion 360 master that `docs/FUSION_GUIDE.md` describes has not been built |
| D-03 | `docs/RESULTS.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`, `docs/LIMITATIONS_ETHICS.md`, `docs/BUILD_DECISION.md` | 11 to 14 | met: `docs/BENCHMARK.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md` and `docs/CALIBRATION_EXPERIMENT.md` (generated), `docs/RESULTS.md`, `docs/LIMITATIONS_ETHICS.md` and `docs/BUILD_DECISION.md` (hand-written) |
| D-04 | Generated reports never overwrite hand-written documents. | all | met: each generated document has its own file name and says "Generated by" in its first lines. The hand-written documents that read them (`docs/RESULTS.md` and the closing documents) are not written by any script. `REPRODUCING.md` lists which is which |
| L-01 | The arm is designed from scratch. No employer design or data is used. Third-party dimensions come from public datasheets, with the source recorded. | all | in progress |
| L-02 | Code and documents are released under PolyForm Noncommercial 1.0.0. CAD and STL files are released under CC BY-NC 4.0. Commercial use requires a separate licence from the author. | 1, 14 | met: `LICENSE` and `LICENSE-CAD.md` are in the repository root and the README states both. Source files carry no per-file notice |

## 5. Hardware constraints (build phase, not needed for simulation)

| Item | Current knowledge |
|---|---|
| Printing | Third-party print service (no printer owned), not yet chosen. The design assumes a 180 x 180 mm bed and PLA or PETG. Both are checked against the chosen service. Each print iteration costs a delivery round trip, so the first order should include a clearance test coupon and the parts most likely to need a second try. |
| Servos | 4 MG996R (large joints, reported in stock by the author on 26/10/2026), 2 MG90S of the positional (not continuous-rotation) type and 1 SG90, from Neriko Electronics. The MG996R travel is about 120 degrees: the author checked the official datasheet on 26/10/2026 (the supplier listing says 180 degrees). The design uses 120 degrees for every joint until the travel is measured. |
| Controller | ESP32 available. Hardware PWM is enough for 6 servos. |
| Servo power | No supply yet. Servos must never be powered from the ESP32 or a laptop USB port. A separate regulated supply with common ground is required, sized from measured currents. The datasheet gives 0.9 A running and 2.5 A stall per MG996R at 6 V, so a 12 V 2 A adapter is probably too small for the full arm (see `docs/SERVO_SPECS.md`). |
| Tools | None beyond improvised. A multimeter is needed before any powered test. |
| Computer | MacBook Pro, Apple silicon. Simulation on CPU. |

## 6. Parameters fixed (26/10/2026)

These are the design-stage values. The CAD starts from them and `scripts/check_design.py` re-checks each dimension change. The study, the alternatives and the assumptions are in `docs/DESIGN.md`.

| Parameter | Value |
|---|---|
| Pick and place area centres | x = 150 mm, y = -90 mm and +90 mm |
| Actuation topology | dual shoulder (two MG996R on J2, load-sharing efficiency 0.8 assumed) |
| L1 (shoulder to elbow) | 140 mm |
| L2 (elbow to wrist) | 140 mm |
| L3 (wrist to tool centre) | 130 mm (100 first, 120 second, 130 final, see below) |
| z0 (shoulder axis height above the table) | 90 mm (60 first, 80 second, 90 final, see below) |
| Load-sharing efficiency of the two shoulder servos (A-11) | nominal 0.8, range 0.6 to 0.95 |
| Servo assignment | J1, J2 (two), J3: MG996R. J4 and gripper: MG90S. J5: SG90 |
| Joint travel assumed | 120 degrees per joint (MG996R datasheet) |

First change to z0 and L3: the stack-up of the yaw servo, the two turret bearings and the turret needs the shoulder axis at least 75.15 mm above the base underside (with the provisional servo outline, `docs/CAD_SPEC.md` section 4), so z0 was raised from 60 to 80 mm and L3 from 100 to 120 mm. Only z0 - L3 = -40 mm enters the reach and torque calculations (the wrist axis relative to the shoulder axis is unchanged) and a test confirms that the two designs give identical results. z0 is measured from the base mounting face, which sits on the table.

Second change to z0 and L3: with the wrist and gripper designed, the roll servo case met the forearm's wrist block at both ends of the wrist range (the tool's angle to the forearm runs from -53 to -109 degrees over the task poses). It needs about 10 mm more distance from the wrist axis and the gripper body cannot move closer to the object (F-07). z0 and L3 were therefore raised together by 10 mm to 90 and 130 mm, which again leaves the reach and torque results unchanged (z0 - L3 = -40 mm, tested).

## 7. Change log

| Date | Change | Reason |
|---|---|---|
| 19/10/2026 | v0.1 drafted | Original |
| 20/10/2026 | v0.2: L-02 licences changed from MIT and CC BY 4.0 to PolyForm Noncommercial 1.0.0 and CC BY-NC 4.0. S-07 marked verified. | The arm may become part of a product. The verification script passed on the author's machine. |
| 26/10/2026 | v0.3: pick and place area centres moved from x = 180 mm to x = 150 mm (section 3). Dual-shoulder topology chosen and the seven-servo count recorded (F-01). F-02 and F-03 restated with the heights, supply voltage and two-servo rule and given design-stage results. F-04 raised from 40 mm to 50 mm. F-05 (base-yaw range) and F-06 (turret bearing) added. P-01, P-03 and P-04 changed for a third-party print service. Section 5 servo, power and printing rows updated. Section 6 filled with the fixed parameters. | Design study (`docs/DESIGN.md`): a single direct-drive shoulder servo fails F-03 at every area position tried; x = 150 mm gives the lowest torque. The opening of 40 mm is too small for a 20 degree yaw error. The choices were confirmed on 26/10/2026. No simulation experiment had been run. |
| 26/10/2026 | v0.3 (later the same day): MG996R travel of 120 degrees confirmed from the official datasheet. Print service still not chosen. The default bed (180 x 180 mm) and materials (PLA, PETG) stand. This file and `docs/PROTOCOL.md` live in `docs/`. The project and package are named robo_arm_mjcf. | Instructions. |
| 26/10/2026 | v0.4: z0 changed from 60 to 80 mm and L3 from 100 to 120 mm (section 6, kinematically identical). A-11 range fixed at 0.6 to 0.95 (section 6). F-06, P-01, P-02 and P-04 updated with the reference-model results. P-01 reworded to allow rotation about the print axis. D-02 now also includes `docs/CAD_SPEC.md` and `docs/FUSION_GUIDE.md`. | CAD: the stack-up forced z0 up, the turret needs two radial bearings to meet F-06, the 176 mm upper arm only fits the part box rotated and the A-11 range now has a stated basis. No experiment had been run. |
| 26/10/2026 | v0.5: P-06 (fatigue of the printed plates) added. Upper arm elbow block wall raised from 4 to 6 mm with R4 fillets at the beam junctions. D-02 includes `docs/TOPOLOGY_STUDY.md`. | Topology study: topology optimisation was not adopted. The same analysis found the highest fatigue stress in the 4 mm wall under the elbow servo pocket (margin 1.25), which the local change raises to 2.0. No experiment had been run. |
| 29/10/2026 | v0.6: z0 changed from 80 to 90 mm and L3 from 120 to 130 mm (section 6, kinematically identical). F-07 (grasp clearances) added. F-01, F-04, M-01 and M-04 statuses updated from the CAD part 2 reference model. | CAD: the roll servo needed 10 mm more clearance from the forearm. The requirement statuses follow `reports/cad_build.md`. No experiment had been run. |
| 30/10/2026 | v0.7: M-02, M-03 and S-01 statuses updated from the pipeline (MJCF generated from CAD tables and meshes, URDF not produced). F-01 inspection is of the MJCF. | Pipeline (`docs/ARM_MASS_PROPERTIES.md`). Masses are from the CadQuery reference model, not Fusion. No experiment had been run. |
| 02/11/2026 | v0.8: S-02, S-03 and S-04 statuses updated from the servo model. Arm mass in M-03 changed to 528.3 g (bearings 26.5 g, not 15 g). | (`docs/DESIGN.md` section 12). No experiment had been run. |
| 05/11/2026 | v0.9: notes added to F-02, F-04 and F-07 from the trajectory runs. F-07 recorded as not met without compensation in simulation. | `docs/TRAJECTORIES.md`. Simulation only, A-15 is an unmeasured assumption. |
| 05/11/2026 | v0.10: no requirement changed. The scenario generator, the physics scene and a collision-aware planner were added. The collision-free pick-and-place results (development seeds) are in `docs/PLANNING.md`. | Simulation only, development seeds only. The S1 and S2 success rates are not benchmark results. |
| 06/11/2026 | v0.11: S-06 recorded as met in simulation from the perception. F-04 not changed: the perception error along the jaw axis at k = 1 is over the 3.5 mm that remains after the servo error, but the whole system passes every development seed at k = 0 and k = 1 (`docs/PERCEPTION.md`). | Simulation only, development seeds only. The camera calibration residual is an assumption (A-09). |
| 06/11/2026 | v0.12: F-04 recorded as met in simulation and F-07 as not met under the servo model (17.2 % of grasps have the pads below 3 mm above the table). R-02 and R-04 recorded as met in simulation. Nothing in the requirement text changed. | (`docs/INTEGRATION.md`, `tests/test_results.py`). Simulation only, development seeds only. The injected errors of the gripper test are an assumption about the error directions. |
| 06/11/2026 | v0.13: S-05 recorded as met and D-03 as started. Nothing in a requirement text changed. | (`docs/BENCHMARK.md`, `docs/RESULTS.md`). The held-out benchmark is simulation only, with the unmeasured assumptions of `docs/PROTOCOL.md` section 8. |
| 07/11/2026 | v0.14: D-03 progress only (`docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`). No requirement text or status changed. | Exploratory analysis, no held-out episode run. |
| 07/11/2026 | v0.15: D-03 progress only (`docs/CALIBRATION_EXPERIMENT.md`). No requirement text or status changed. | Exploratory experiment on development seeds; no held-out episode run. |
| 07/11/2026 | v0.16: D-01, D-02, D-03, D-04 and L-02 recorded as met, R-01 and R-05 as in progress with what was and was not checked, P-03, P-04 and P-05 from not started to in progress. D-02's list of files changed to those that exist. No requirement text other than the D-02 file list changed and no requirement was re-verified. | (`REPRODUCING.md`, `scripts/audit_documents.py`, `docs/BUILD_DECISION.md`, `docs/LIMITATIONS_ETHICS.md`, `docs/REPORT.md`). The P statuses record work done on Days 3 to 5 that the table did not show. |
| 07/11/2026 | v0.17: progress only. R-01 and R-05 notes unchanged in status. `docs/INTERACTION_EXPERIMENT.md` added to the generated documents and a CI workflow written but not run. No requirement text or status changed. | (exploratory pair experiment on development seeds, no held-out episode run). |