# PROTOCOL

Status: **v1, reviewed on 20/10/2026, amended on 26/10/2026 and 02/11/2026 before any experiment (section 12).** This document is the frozen evaluation protocol once the commit containing it is tagged `protocol-v1`. After the tag, changes are allowed only through the amendment log in section 12. Nothing in this protocol may be changed because of what a held-out result looked like.

## 1. Questions

Primary: what is the end-to-end success rate of the pick-and-place pipeline (perception, planning, control, grasp) on the printed-arm simulation under modelled servo non-idealities?

Secondary, all prespecified:

1. How much does each of three components cost or contribute: servo non-idealities, perception noise, collision-aware planning?
2. How does success rate degrade as simulated parameters move away from nominal (domain randomisation scale)?

No other comparisons are reported as findings. Anything else is labelled exploratory.

## 2. Scenario families

| Family | Description | Used for |
|---|---|---|
| S0 | Fixed nominal object pose and target. No randomness. | Sanity checks on development seeds only. Never reported as a headline. |
| S1 | Object pose random in the pick area, target random in the place area, no obstacles. | Headline, ablations, randomisation curve |
| S2 | As S1, plus 2 static cylindrical obstacles (15 mm radius, 100 mm tall) placed at random in the corridor x in [100, 200] mm, y in [-45, 45] mm, at least 40 mm from the object footprint and the target zone. | Headline, ablations, randomisation curve |

Areas and object are defined in `docs/REQUIREMENTS.md` section 3. A scenario is a pure function of (seed, family): the random generator is `numpy.random.default_rng(numpy.random.SeedSequence([seed, family_id]))`. Scenarios whose initial object pose or target is in collision with an obstacle are rejected and redrawn from the same generator. Cases where no collision-free solution exists are not removed. They count as failures (category `planning_failure`).

## 3. Seeds

| Set | Seeds | Use |
|---|---|---|
| Smoke | 0 to 19 | Quick tests. A subset of development. |
| Development | 0 to 999 | Debugging, tuning, any look at results is allowed. |
| Held-out (HO) | 10000 to 10499 (500 seeds) | Headline and ablations. Never run before |
| Reserve | 20000 to 20499 (500 seeds) | Used only if HO is spent or invalidated (section 9). |

## 4. Configurations

All configurations are evaluated on the same 500 HO seeds, so comparisons are paired.

| ID | Configuration | Families |
|---|---|---|
| C0 | Full system: rendered-image perception, collision-aware planner, servo model with nominal assumptions | S1, S2 |
| A1 | As C0 with servo latency, backlash, deadband and quantisation set to zero. Torque limit and speed limit are kept. | S1, S2 |
| A2 | As C0 with ground-truth object pose instead of perception | S1, S2 |
| A3 | As C0 with the planner replaced by a straight-line inverse-kinematics path with no collision checking | S2 |
| R1 to R4 | As C0 with randomisation scale k = 0.5, 1.0, 1.5, 2.0 (k = 0 is C0) | S1, S2 |

Randomisation draws each listed parameter uniformly from its range in section 8, scaled about the nominal value by k, once per episode, from a generator seeded by (seed, family, "dr"). Ranges are fixed in this document before any run.

Total HO episodes: 15 configuration-family cells x 500 = 7,500 (C0, A1, A2: 2 families each; A3: 1; R1 to R4: 2 each).

Compute budget: up to 8 wall-clock hours on the laptop with multiprocessing. If the budget is exceeded, all cells are reduced to the same smaller n through an amendment made before running. n is never reduced for one cell only.

## 5. Task and success definition

An episode succeeds only if all of the following hold at 1.0 s after the gripper has released the object, with the episode ended within 30 s of simulated time:

1. The object centre is within 15 mm (in x and y) of the target centre.
2. The object is upright: its vertical axis is within 10 degrees of the world z axis.
3. The object is at rest: linear speed below 5 mm/s and angular speed below 0.1 rad/s.
4. The object is on the table (centre height within 3 mm of 15 mm).
5. No arm collision occurred: no contact between any arm geom other than the gripper fingers and the table or an obstacle, at any time in the episode. Finger contact with the table is allowed during the grasp.
6. No obstacle moved by more than 5 mm.

Grasping is contact-based under friction. An assisted grasp (an equality constraint holding the object) may be used for debugging planning only. Results using it are labelled and are never reported as a headline or ablation.

## 6. Metrics

Headline: **success rate** with a 95% Wilson confidence interval, per configuration and family, n = 500 each.

For a paired comparison of configuration X against C0 on the same seeds: the difference in success rate with a 95% bootstrap confidence interval (10,000 resamples of seeds, generator seed 12345). Only the comparisons A1 vs C0, A2 vs C0 (S1 and S2) and A3 vs C0 (S2) are prespecified. No significance threshold is claimed.

Secondary (reported with median, interquartile range and 95th percentile, over successful episodes unless stated):

- Cycle time (simulated seconds from start to release).
- Placement error (mm, centre to target).
- Planning time (wall-clock milliseconds, all episodes).
- Torque saturation: fraction of control steps in which any joint is at its torque limit (all episodes).
- Perception error: position (mm) and yaw (degrees) versus ground truth (all episodes where an object was detected), plus the detection rate.

## 7. Failure taxonomy

Each failed episode gets exactly one category, set by an **earliest-event rule**: the category of the first failure event in the episode timeline, except that `sim_instability` takes precedence over all others.

| Category | Definition |
|---|---|
| sim_instability | NaN or non-finite state or a MuJoCo warning that stops the episode |
| perception_failure | No object detected or position error above 20 mm or yaw error above 20 degrees at the time the grasp is planned |
| planning_failure | No inverse-kinematics solution or no collision-free plan found within the planning time limit |
| collision | Arm collision or obstacle displacement as in success criteria 5 and 6 |
| grasp_failure | Object centre not at least 30 mm above its starting height after the lift |
| drop_in_transit | Object lost after a successful lift and before release |
| placement_error | Released and at rest, but outside success criteria 1 to 4 |
| timeout | 30 s simulated time elapsed before release |
| unclassified | None of the above. This count must be reported and should be zero. |

The classifier is code in `src/` with unit tests. Its category definitions match this table.

## 8. Assumption register

None of these values has been measured on hardware. They are modelling assumptions, to be replaced by bench measurements if servos are bought. Each has a randomisation range (used at k = 1) and the hardware measurement that would replace it.

| ID | Parameter | Nominal | Range at k = 1 | How to measure on hardware |
|---|---|---|---|---|
| A-01 | Usable torque as a fraction of datasheet stall torque at the supply voltage | 0.6 | 0.4 to 0.8 | Lever arm and kitchen scale at the servo horn, at the actual supply voltage |
| A-02 | No-load speed as a fraction of datasheet speed | 1.0 | 0.7 to 1.0 | Phone slow-motion video over a known angle |
| A-03 | Position command quantisation | 0.5 degrees | 0.25 to 1.0 degrees | Step the command in small increments and observe horn motion |
| A-04 | Deadband | 0.5 degrees | 0 to 1.5 degrees | Small command reversals, observe horn motion |
| A-05 | Backlash (gear train plus horn) | 0.5 degrees | 0 to 2 degrees | Push the loaded horn both ways against a reference mark |
| A-06 | Command-to-motion latency | 20 ms | 10 to 40 ms | Video of LED toggled with the command versus first horn motion |
| A-07 | Object-gripper sliding friction coefficient | 0.6 | 0.3 to 1.0 | Inclined-plane test with the printed pad and the object |
| A-08 | Object mass | 20 g | 14 to 26 g | Kitchen scale |
| A-09 | Camera extrinsic perturbation (position, orientation) | 0 mm, 0 degrees | 0 to 3 mm, 0 to 1 degree | Calibration residual against a printed target |
| A-10 | Image noise (Gaussian, standard deviation of pixel intensity) | 2 of 255 | 0 to 6 of 255 | Camera sensor noise measurement |
| A-11 | Load-sharing efficiency of the two MG996R servos driving the shoulder (1.0 = their torques add fully) | 0.8 | 0.6 to 0.95 | Bench test, after trimming the two servos against each other for minimum idle current: hold a known load on the joint with one servo and with both, compare the load at which the horn slips. Range from the model in `src/robo_arm_mjcf/sharing.py` (each servo a saturating proportional controller, rest-position offset 0.5 to 2.0 degrees, from the A-04 deadband range plus 0.5 degrees of trim residual, backlash excluded because gravity loads the shoulder in one direction, saturation error 2.5 to 15 degrees) gives 0.6 to 0.98, central value 0.93, the upper end is rounded down to 0.95 and the nominal is deliberately below the central value. The saturation error range is a judgement, not a datasheet value |
| A-12 | Torque-speed law of a servo: the torque it can deliver in the direction of motion falls linearly from the usable torque at standstill to zero at the no-load speed (braking torque is the full usable torque) | linear | linear to a 1.5-power fall (a flatter curve) | Hold a known load with a pulley, record the speed at which it rises for three loads, at the actual supply voltage |
| A-13 | Inertia of one servo seen at its output shaft (gear train and rotor), including the pinion for the gripper | 0.0005 kg.m2 | 0.0002 to 0.005 kg.m2 | Step response of an unloaded horn with a known inertia bar: inertia = torque at the start of the step / initial angular acceleration |
| A-14 | Viscous friction of a servo as a fraction of its usable torque reached at the no-load speed | 0.1 | 0.03 to 0.3 | Free coast-down of the unpowered horn with a known inertia bar or the speed under a light load |
| A-15 | Position-loop saturation error: the angle error at which a servo reaches its usable torque (sets the simulated stiffness) | 7.5 degrees | 2.5 to 15 degrees | Hang a known mass on a lever, read the angle error against load, take the slope |

The datasheet torque and speed values for the chosen servos, with the source of each number, are in `docs/SERVO_SPECS.md`. Their use in the design is in `docs/DESIGN.md`.

## 9. Conduct rules

1. **Freeze.** The protocol is frozen by tagging the commit `protocol-v1` after your review. The tag is required before any HO run.
2. **Development.** All tuning, debugging and parameter choices use development seeds only.
3. **Single run.** Each (configuration, family) cell runs once on the HO seeds. All cells are reported. No cell is dropped, rerun or replaced because of its outcome.
4. **No retuning.** After the first HO result is seen, code and parameters that affect results are not changed.
5. **Bug found after HO.** If a defect is found that would change results, the HO set is declared spent. The defect is documented and fixed and the affected cells are rerun on the reserve seeds. Both sets of results stay in the repository and both are reported.
6. **Exclusions.** No episode is excluded after the fact. A `sim_instability` episode counts as a failure. If more than 1% of episodes in any cell are instabilities, the cause is investigated using the reserve seeds before any claim is made.
7. **Versions.** Results are tied to the pinned software versions. Bit-exact reproduction across other platforms is not claimed.

## 10. Reporting commitments

- Every cell is reported with its confidence interval, whatever the result.
- If the headline success rate is below 50%, it is reported as it is and the failure analysis explains it. The scope is not changed afterwards to improve it.
- Hypotheses and findings are kept separate. A statement about why something failed is a hypothesis unless an ablation or test in this protocol supports it.
- The report states that all results are from simulation with assumed servo parameters and that no hardware validation exists.
- Every number in the documents comes from a generated table (requirement R-05). A final audit compares each document against the results files.

## 11. Sim-to-real gap table

For each assumption in section 8, `docs/SIM2REAL_GAP.md` records the nominal value used, how sensitive success rate was to it (from the randomisation curve and the A1 ablation) and the measurement that would replace it. Items not exercised by any experiment are marked as such.

## 12. Amendment log

| Date | Section | Change | Reason | Results seen before change? |
|---|---|---|---|---|
| 19/10/2026 | all | v0.1 drafted | Original | no |
| 20/10/2026 | all | Reviewed and accepted as v1. Wording of the status line changed. No protocol values changed. | Freeze before any experiment | no |
| 26/10/2026 | 2 (S2 corridor) | Obstacle corridor x range changed from [120, 240] mm to [100, 200] mm. | The pick and place areas moved from x = 180 mm to x = 150 mm (`docs/REQUIREMENTS.md` v0.3). With the old corridor the arm cannot lift the cube over an obstacle at its far end (highest tool-centre height 66 mm against the 125 mm needed). With the new corridor the farthest obstacle position is 205 mm from the base axis, where the design reaches 129.5 mm. A wider corridor of [90, 210] mm fails (116.9 mm). | no (no experiment run) |
| 26/10/2026 | 8 (A-11) | Added assumption A-11, load-sharing efficiency of the two-servo shoulder, nominal 0.8, range 0.6 to 1.0 at k = 1. | The dual-shoulder topology was chosen in the design study, which assumes 0.8. The assumption was previously unlisted. The range is a judgement. | no (no experiment run) |
| 26/10/2026 | 8 (A-11) | Range of A-11 changed from 0.6 to 1.0 to 0.6 to 0.95 and its basis stated (load-sharing model). The bench test now follows a trim of the two servos. Nominal 0.8 unchanged. | The range was a judgement with no stated basis. The model in `sharing.py` gives 0.6 to 0.98 with a central value of 0.93. 1.0 is excluded because two position-controlled servos with any rest offset cannot share perfectly. | no (no experiment run) |
| 02/11/2026 | 8 (A-12 to A-15) | Added assumptions A-12 (linear torque-speed law), A-13 (servo output inertia), A-14 (viscous friction fraction) and A-15 (position-loop saturation error, previously only the judgement noted under A-11). | Servo model (`src/robo_arm_mjcf/servo_model.py`). The values were already used as placeholders (damping 0.02, armature 0.0005, 7.5 degrees) without being listed. | no (no experiment run) |
| 05/11/2026 | 2 (family ids, S2 geometry) | Clarified, no value changed: family ids are S0 = 0, S1 = 1, S2 = 2 in `SeedSequence([seed, family_id])`. "Object footprint" and "target zone" are read as the circle that circumscribes the cube (half diagonal 21.2 mm) at the object position and at the target, so each obstacle axis is at least 15 + 21.2 + 40 = 76.2 mm from both. The two obstacles are at least 35 mm apart (axes). Draws that break these rules are redrawn from the same generator, after 50 failed obstacle draws the object and target are redrawn too. The target keeps the object's yaw. | Scenario generator (`src/robo_arm_mjcf/scenario.py`). The protocol did not number the families or define the footprint. | no held-out seed run, development seeds 0 to 149 were run after this reading was fixed |
| 05/11/2026 | 2, 5 (physics of the scene) | Clarified, no value changed: obstacles are free cylinders of density 1000 kg/m3 (71 g) with friction 0.6, the cube is a free 20 g box with friction 0.6, the table has friction 0.8, the arm starts each episode at the ready pose, tool point (150, 0, 150) mm pointing down, gripper closed. Criterion 5 counts contacts of every arm geom except the finger pads with the table or an obstacle and of the pads with an obstacle (the stricter of the two readings of "other than the gripper fingers", finger contact with the table stays allowed), the base and the finger meshes are not collision geometry. | Scene (`src/robo_arm_mjcf/scene.py`, `episode.py`). The protocol gave no obstacle mass, no friction and no start pose. The home pose (tool point at 75 mm) lies inside the S2 corridor obstacles, which are 100 mm tall. | no held-out seed run |
| 06/11/2026 | 2, 4, 5 (start pose, sensor) | Clarified, no value changed: every episode starts with the arm in the stow pose (folded over its base, outside the camera's view of the work area, `mjcf_build.STOW_DEG`), in all configurations, replacing the ready pose of the 05/11/2026 entry. The sensor is one overhead RGB camera 450 mm above (150, 0) mm, 640 x 480 pixels, vertical field of view 50 degrees, diffuse light, one image per episode taken at the start. The objects are marked (red cube, blue cylinders, beige table). The intrinsics are exact. The target centre is given to the system, not perceived. A2 replaces the estimate of the cube pose and the obstacle positions by the true values. | (`src/robo_arm_mjcf/camera.py`, `perception.py`, `system.py`). The protocol said "overhead RGB or RGB-D" and gave no geometry. The ready pose hides obstacles of the corridor from an overhead camera. | no held-out seed run, development seeds 0 to 149 were run after this reading was fixed |
| 06/11/2026 | 4, 8 (A-09, A-10 at scale k) | Clarified, no value changed: at scale k the image noise sigma is drawn uniformly from [2 - 2k, 2 + 4k] grey levels (floored at 0), the camera translation has a size uniform in [0, 3k] mm and the rotation a size uniform in [0, k] degrees, each in a uniformly random direction, once per episode. k = 0 is the nominal value (sigma 2, no calibration residual). Streams: `SeedSequence([seed, family_id, s])` with s = 77 (image noise), 78 (camera error), 79 (sigma), 99 (planner). | (`src/robo_arm_mjcf/system.py`). The protocol gave the ranges at k = 1 but not the draw. | no held-out seed run |
| 06/11/2026 | 7 (perception_failure) | Clarified: `perception_failed` is true when no cube was detected or the position error of the estimate is above 20 mm or its yaw error (modulo 90 degrees) is above 20 degrees. The error is that of the estimate used for planning, measured against the true pose at the time of the image. | (`SystemResult.perception_failed`). The classifier of all categories is not yet written. | no held-out seed run |
| 06/11/2026 | 4 (A1) | Clarified, no value changed: A1 sets the servo latency, backlash, deadband and quantisation to zero (`system.A1_OFF`). The 20 ms command frame, the torque limit and the speed limit stay. | (`src/robo_arm_mjcf/system.py`). The row said "latency, backlash, deadband and quantisation" and kept torque and speed limits, the frame was not mentioned. | no held-out seed run |
| 06/11/2026 | 7 (drop_in_transit, collision, grasp_failure, timeout) | Clarified, no value changed: an object is "lost" when its centre is more than 25 mm from the tool point at any control step between the end of the lift and the start of the release, after a successful lift (25 mm is new, the protocol gave no number). The collision event is the earlier of the first forbidden arm contact and the first time an obstacle has moved over 5 mm. The grasp_failure event is stamped at the end of the lift. The timeout event is stamped at 30 s, whether the run was stopped at 30 s before the gripper had opened or the 1.0 s evaluation fell after 30 s. perception_failure and planning_failure are stamped before the arm moves (-2 s and -1 s), so they precede every physical event. | (`src/robo_arm_mjcf/failure.py`, `episode.py`). The earliest-event rule needs a time for each event. | no held-out seed run |
| 06/11/2026 | 6 (secondary metrics) | Clarified, no value changed: torque saturation is the share of 20 ms control frames in which at least one of the five arm joints is at its torque limit (the gripper is not counted). Planning time is wall-clock time of the planner on the machine of the run, over episodes in which the planner ran. Cycle time is the simulated time until the gripper has finished opening at the target. | (`src/robo_arm_mjcf/episode.py`, `scripts/run_integration.py`). The protocol named the metrics without defining them. | no held-out seed run |
| 06/11/2026 | 4, 8 (randomisation R1 to R4) | Clarified, no range changed: for each assumption of section 8 except A-09 and A-10 (which keep the draws of 06/11/2026 above) the episode draws one value uniformly from `[nominal + k (low - nominal), nominal + k (high - nominal)]`, where low and high are the k = 1 range, in the fixed order A-01 to A-08, A-11 to A-15, from `default_rng(SeedSequence([seed, family_id, 100]))` (the stream "dr" is the number 100) and clips it to a physical floor and ceiling (`randomisation.LIMITS`, at k = 1 none is active): A-01 0.05 to 1, A-02 0.1 to 1, A-03 at least 0.01 degrees, A-06 at least 10 ms (the half frame the model already contains), A-07 at least 0.05, A-08 at least 2 g, A-11 at most 1, A-12 1 to 3, A-13 at least 2e-5 kg.m2, A-15 at least 1 degree. The same uniform number is used at every k. | (`src/robo_arm_mjcf/randomisation.py`). The protocol said "uniformly from its range, scaled about the nominal value by k" without the clipping that a negative friction or a latency shorter than the model's half frame would need. | no held-out seed run |
| 06/11/2026 | 8 (what each assumption changes) | Clarified, no value changed: A-01 scales the usable torque of all six servos (the gripper force included), A-02 their no-load speeds, A-11 scales the J2 torque (two servos) by A-11 / 0.8 in addition, A-07 is the friction coefficient of the cube and of both finger pads (the table keeps 0.8 and the obstacles 0.6), A-08 is the cube's mass, its inertia scaled with it, A-12 is the exponent p of the fall `1 - (v / v_nl) ** p` of the torque with speed (p = 1 is linear, 1.5 is the flatter curve of the range), A-13 and A-14 are the armature and the viscous friction of the joints (the gripper's as in `mjcf_build.py`), A-15 sets the position-loop stiffness kp = torque / error with kv = 0.05 kp. The planner, the trajectory limits and the gravity feed-forward keep the nominal model and the nominal stiffness: only the plant is randomised, so a stiffness different from the nominal leaves a residual sag or lift of the tool (F-07). | (`src/robo_arm_mjcf/randomisation.py`, `servo_model.py`). The register named the quantities, not the model quantities they change. | no held-out seed run |
| 06/11/2026 | 9 (single run, resumption) | Clarified, no value changed: `scripts/run_benchmark.py` writes `results/heldout/FREEZE.json` (protocol tag, SHA-256 of the library code, parameter table, generated model, meshes, this document and the runner, the 15 cell hashes, software versions) before the held-out run and refuses to run when any of them differs, when `--confirm` is missing or when `results/heldout/DONE.json` exists. An interrupted run is resumed: episodes already in `episodes.csv` are not run again, the others are run as they would have been (an episode is a pure function of seed, configuration and frozen code). | Rules 1, 3 and 4 as code. | no held-out seed run |