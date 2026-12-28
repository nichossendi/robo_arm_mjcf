# robo_arm_mjcf: report

Status: **07/11/2026, hand-written.** A short account of the project for a reader who has not seen the repository. Figures quoted here are in the generated documents named next to them (requirement R-05, checked by `scripts/audit_documents.py`). All results are simulation results with assumed servo, friction, mass and camera parameters. Nothing was built or measured on hardware.

## Summary

I designed a 3D-printable five-degree-of-freedom pick-and-place arm with a parallel gripper, driven by hobby servos and built a reproducible pipeline from its CAD tables and meshes to a MuJoCo simulation with a servo model, a collision-aware planner and image-based perception. I evaluated it with a protocol written and tagged before the held-out run: 15 configurations of 500 episodes each, run once. With the nominal assumptions the full system placed the cube in 500 of 500 episodes in each of two scenario families. When the unmeasured assumptions were drawn from the ranges I judged plausible for hobby servos, it succeeded in 99.0 % (S1) and 94.2 % (S2) of episodes and at twice that spread in 62.2 % and 49.6 %. The error analysis and one follow-up experiment say which hardware measurements would matter most: the servo position-loop stiffness, the deadband and the camera calibration. The conclusion is a staged build decision, not a claim that the arm works (`docs/BUILD_DECISION.md`).

## 1. The arm

The arm has five revolute joints (base yaw, shoulder, elbow, wrist pitch, wrist roll) and a rack-and-pinion parallel gripper that opens to 52.6 mm. Seven servos drive it: four MG996R (yaw, elbow and two on the shoulder), two MG90S (wrist pitch, gripper) and one SG90 (wrist roll). The topology came from a design study before any CAD: a single direct-drive shoulder servo failed the static torque requirement (F-03) at every pick-and-place position tried, so the shoulder is driven by two servos with an assumed load-sharing efficiency of 0.8 (`docs/DESIGN.md` sections 5, 6 and 9). Links are 140 mm and 140 mm with a 130 mm wrist-to-tool distance. The base turret rides on two bearings so that the weight and tipping moment of the arm do not reach the yaw servo shaft (F-06). A mounting plate with a defined hole pattern and a `base_link` frame are provided so that the same arm can later go on a mobile base.

![The arm](figures/assembly_far_low.png)

*Figure 1. Assembly render of the reference CAD model (`scripts/render_assembly.py`).*

The CAD is a scripted reference model (CadQuery). The Fusion 360 master does not exist yet and twenty-one servo dimensions are provisional until the servos are measured (`docs/CAD_SPEC.md`, `cad/PRINT_NOTES.md`).

## 2. From CAD to simulation

`scripts/build_mjcf.py` turns the CAD tables and meshes into a MuJoCo model. Tests compare the generated masses and centres with the CAD side and the forward kinematics with the analytic ones. Position actuators in the MJCF are ideal. A servo model wraps them and implements the 20 ms command frame, latency, quantisation, deadband, backlash, a torque-speed limit and a position-loop saturation that sets the stiffness, each switchable alone (`docs/ACTUATORS.md`, `docs/DESIGN.md` section 12). Inverse kinematics keeps the tool pointing down. Trajectories respect speed and acceleration limits and are executed with a gravity feed-forward. An RRT-Connect planner avoids free cylindrical obstacles in a physics scene with a friction-held cube (`docs/TRAJECTORIES.md`, `docs/PLANNING.md`). Perception estimates the cube pose and the obstacle positions from a rendered overhead image, with a camera calibration residual and image noise that are assumptions (`docs/PERCEPTION.md`). Every episode writes one row with the outcome, a failure category from a taxonomy with an earliest-event rule and secondary metrics (`docs/INTEGRATION.md`).

![A rendered camera image and the estimate](figures/perception_example.png)

*Figure 2. Example of the overhead image and the estimated poses (`scripts/run_perception.py`).*

## 3. The protocol

The evaluation protocol (`docs/PROTOCOL.md`, tag `protocol-v1`) fixes the configurations, the seeds, the metrics, the statistics and the rules of conduct before any held-out run. The held-out seeds 10000 to 10499 were used once. The code, parameter table, model, meshes and cell definitions were hashed into `results/heldout/FREEZE.json` first and the runner refuses to run if any of them changed or if the run is already done. Development seeds (0 to 999) were used for all tuning. There are two scenario families: S1 (one cube) and S2 (the same with two cylindrical obstacles in the corridor between the pick and place areas). The ablations are A1 (servo latency, backlash, deadband and quantisation off), A2 (true poses instead of perception) and A3 (straight path, no collision checking). R1 to R4 draw all fifteen unmeasured assumptions of the register at scale k = 0.5, 1, 1.5, 2.

## 4. Results

*Table 1. Success rate with the 95 % Wilson interval, 500 held-out episodes per cell (from `docs/BENCHMARK.md`, Table 1).*

| Cell | Configuration | S1 | S2 |
|---|---|---|---|
| C0 | full system | 100.0 % (99.2 to 100.0) | 100.0 % (99.2 to 100.0) |
| R1 | randomisation k = 0.5 | 100.0 % (99.2 to 100.0) | 99.8 % (98.9 to 100.0) |
| R2 | randomisation k = 1.0 | 99.0 % (97.7 to 99.6) | 94.2 % (91.8 to 95.9) |
| R3 | randomisation k = 1.5 | 86.6 % (83.3 to 89.3) | 72.8 % (68.7 to 76.5) |
| R4 | randomisation k = 2.0 | 62.2 % (57.9 to 66.3) | 49.6 % (45.2 to 54.0) |

![Success against the randomisation scale](figures/degradation_curve.png)

*Figure 3. Success against the randomisation scale for the held-out cells C0 and R1 to R4 (`docs/ERROR_ANALYSIS.md`).*

* **At nominal values nothing failed**, and neither A1 nor A2 changed that, so the benchmark is saturated there. The paired differences against C0 are exactly 0.0 points. The removal of collision checking (A3) lowered success in S2 to 1.0 % (0.4 to 2.3), so the planner does real work (`docs/BENCHMARK.md`, Tables 1 and 2).
* **Success fell as the assumptions moved away from nominal, faster in S2.** In S1 the failures were mostly grasp failures, in S2 collisions came in beside them. None was a perception or planning failure and there were no timeouts (Table 3 of `docs/BENCHMARK.md`).
* **At nominal values the median cycle time was 7.5 s (S1) and 8.1 s (S2) and the median placement error 2.8 mm and 3.4 mm** (Table 4).

## 5. What drives the failures and what a measurement is worth

These analyses are exploratory (development seeds or the existing held-out rows, no new held-out episode) and none was prespecified.

* **Associations.** In the randomised held-out cells, the deadband, the camera rotation and a servo stiffness away from nominal in either direction separated failures from successes best (`docs/ERROR_ANALYSIS.md`, Part 2). Friction and object mass did not.
* **One at a time, then together.** With each group of assumptions at k = 2 alone, no single plant assumption lost many episodes. The thirteen plant assumptions together lost 20 of 100 (S1) and 37 of 100 (S2), against 1 and 23 added one by one. The assumptions interact, so one well-measured parameter does not make the rest safe. A guess of mine, that friction and torque drove the grasp failures, was wrong for friction and is corrected in `docs/RESULTS.md`.
* **Pairs.** On development seeds, the deadband lost far more episodes together with the camera error or the backlash than the two lose separately. Pairs among the other assumptions interacted little and pairs of assumptions that lose nothing alone lost nothing (`docs/INTERACTION_EXPERIMENT.md`). The mechanism is a hypothesis.
* **What a stiffness measurement is worth.** The gravity feed-forward cancels the sag of each servo using its nominal stiffness. Given the true stiffness plus a measurement error of 25 %, the success rate at k = 2 (both families, development seeds) rose from 61 % to 71 %, the same as with the exact value. A 50 % error gave 66 %, which cannot be told from no measurement (`docs/CALIBRATION_EXPERIMENT.md`, Table 3). Most of the loss stayed, because the other assumptions are untouched.
* **Sim-to-real table.** For each of the fifteen assumptions `docs/SIM2REAL_GAP.md` gives the nominal value, the sensitivity and the bench measurement that would replace it. The first three to measure are the stiffness (a mass on a lever), the deadband (small command reversals) and the camera calibration (a printed target).

## 6. What this does not show

The assumptions are unmeasured, so the success rates are conditional on them. The ranges are my estimates and the cells beyond k = 1 extrapolate. The model leaves out printed-part flexure, servo-to-servo variation, supply sag and real lighting. Requirement F-07 (pad clearance at the grasp) is not met under the servo model and F-03 fails in the worst combined case. The grasp-type experiment and the ROS 2 wrapper were not done and the Fusion 360 master does not exist. The full list is in `docs/LIMITATIONS_ETHICS.md`.

## 7. Decision and next steps

Conditional go, in stages (`docs/BUILD_DECISION.md`): first the bench measurements with the servos in hand, with pass criteria written before the measurement, then a print coupon and the real servo outlines, then the whole arm driven open loop, the camera last. The simulation stands as a complete study without any hardware and a single measured parameter that replaces an assumption, with the experiments rerun, would be the most credible next result.

## 8. Reproducing and finding things

`REPRODUCING.md` lists one command per result. The documents are in `docs/`: requirements and protocol (`REQUIREMENTS.md`, `PROTOCOL.md`), design (`DESIGN.md`, `CAD_SPEC.md`, `TOPOLOGY_STUDY.md`, `FUSION_GUIDE.md`, `SERVO_SPECS.md`, `ACTUATORS.md`), the pipeline results (`TRAJECTORIES.md`, `PLANNING.md`, `PERCEPTION.md`, `INTEGRATION.md`), the benchmark and its analysis (`BENCHMARK.md`, `RESULTS.md`, `ERROR_ANALYSIS.md`, `SIM2REAL_GAP.md`, `CALIBRATION_EXPERIMENT.md`) and the closing documents (`BUILD_DECISION.md`, `LIMITATIONS_ETHICS.md`). Generated documents say so in their first lines and are never edited by hand.