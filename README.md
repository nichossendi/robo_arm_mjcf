# robo_arm_mjcf

**A reproducible CAD-to-MuJoCo pipeline and seeded benchmark for a 3D-printable, hobby-servo pick-and-place arm.**

> **Status: Day 14 of 14 complete, with three additions made afterwards (Day 15): rendered episode clips (`docs/media/`), a continuous-integration workflow that has not yet run on GitHub, and an exploratory test of pairs of assumptions (`docs/INTERACTION_EXPERIMENT.md`).** The environment check, requirements, evaluation protocol, the kinematic and torque design study (`docs/DESIGN.md`) and a scripted reference model of the whole arm, CAD parts 1 and 2 (`docs/CAD_SPEC.md`) and the CAD-to-MuJoCo pipeline (`scripts/build_mjcf.py`, generating `sim/robo_arm.xml` from CAD tables and meshes) exist. The Fusion 360 CAD master and the results do not exist yet. The servo outlines in the CAD are provisional until the real servos are measured; a servo model (command frame, latency, quantisation, deadband, backlash, torque-speed limit) wraps the MJCF's ideal position actuators (Day 6, `docs/ACTUATORS.md`), and inverse kinematics, trajectories and a collision-aware RRT-Connect planner run in a physics scene with a friction-held cube and free obstacles (Days 7 and 8, `docs/TRAJECTORIES.md`, `docs/PLANNING.md`), and the cube and obstacle poses are estimated from a rendered overhead camera image (Day 9, `docs/PERCEPTION.md`), and the whole system is run as an integrated pick-and-place with the failure taxonomy, the secondary metrics and a gripper test under contact (Day 10, `docs/INTEGRATION.md`), and the benchmark of 15 cells has been run once on the held-out seeds (Day 11, `docs/BENCHMARK.md`, `docs/RESULTS.md`), analysed for what drives its failures and for what each assumption would need measured (Day 12, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`), and an exploratory experiment asks what a bench measurement of the servo stiffness would be worth to the controller (Day 13, `docs/CALIBRATION_EXPERIMENT.md`); the project is closed with a report, a staged build decision and the limitations and ethics (Day 14, `docs/REPORT.md`, `docs/BUILD_DECISION.md`, `docs/LIMITATIONS_ETHICS.md`). This README describes the plan and is updated as each part is finished. Nothing here has been validated on hardware, and all results will be simulation results.

## Demonstration

Three episodes of the full system in simulation, rendered by `scripts/render_episodes.py` (a free camera, not the camera of the perception; development seeds; a demonstration, not a result). Left to right: a success at nominal values with two obstacles, a grasp failure when every assumption is randomised at twice the range of the register, and a collision in the same setting. `docs/media/episodes.mp4` has the three one after the other.

| Success (nominal, S2) | Grasp failure (k = 2, S1) | Collision (k = 2, S2) |
|---|---|---|
| ![Success](docs/media/episode_success.gif) | ![Grasp failure](docs/media/episode_grasp_failure.gif) | ![Collision](docs/media/episode_collision.gif) |

## What this project is

robo_arm_mjcf designs a 5-DoF arm with a parallel gripper from scratch in Fusion 360, using parts that can be printed in PLA or PETG (or a similar material) by a print service and driven by common hobby servos (MG996R and SG90 class) and an ESP32. The project then builds the path from that CAD model to a physics simulation and measures how well the arm does a pick-and-place task.

The aim is a result that someone else can reproduce and check, not a demo. The evaluation protocol is written down and frozen before any held-out run, and every number in the documents is generated from results files.

## What it will contain

1. **A printable arm design.** Dimensions chosen from workspace and static-torque analysis before modelling, parts that fit a 170 mm print volume, and a defined mounting interface so the same arm can later be fitted to a mobile base.
2. **A CAD-to-simulation pipeline.** A script that turns Fusion 360 exports (meshes plus a parameter table) into a MuJoCo model, with tests that compare mass, centre of mass and kinematics against the CAD data.
3. **A servo model.** Torque and speed limits, deadband, quantisation, backlash and latency, each switchable, so the cost of real hobby-servo behaviour can be measured.
4. **Planning and perception.** Inverse kinematics, trajectories, a sampling-based collision-aware planner, and an object pose estimate from rendered camera images.
5. **A benchmark.** Seeded scenarios, success rate with 95% confidence intervals, prespecified ablations, a domain-randomisation sweep, and a failure taxonomy.
6. **A sim-to-real gap table.** Each modelling assumption is listed with the hardware measurement that would replace it.

## Scope

In scope: the arm, the pipeline, the simulation, and the benchmark.

Not in scope: a mobile base (a separate later project; only the mount interface is provided here), learning-based control, tactile sensing, and hardware experiments. A decision on building the arm is made after the simulation phase and recorded in `docs/BUILD_DECISION.md`.

## Quick start

Requires Python 3.10 and macOS on Apple silicon (other platforms are untested). From the repository root:

```bash
conda create -n robo_env python=3.10
conda activate robo_env
pip install -r requirements-dev.txt   # requirements.txt is enough to run the simulation; the dev file adds scipy, matplotlib and pytest
python scripts/verify_mujoco.py
```

The last command checks that MuJoCo and NumPy import, that a dropped box comes to rest at the correct height, that an undamped pendulum conserves energy, and that two identical runs give identical results. It should end with `OVERALL: PASS`. To open the MuJoCo viewer, run `python -m mujoco.viewer`.

### CAD-to-MuJoCo pipeline

```bash
python scripts/build_mjcf.py              # needs CadQuery: export tables and meshes, write sim/robo_arm.xml and docs/ARM_MASS_PROPERTIES.md
python scripts/build_mjcf.py --no-export  # MuJoCo only: regenerate the model and report from cad/ and sim/
python scripts/build_mjcf.py --fusion-csv FILE   # compare a Fusion mass-property export with the reference (S-01)
```

### Trajectories and planning

```bash
python scripts/run_trajectories.py            # F-02 reachability and grasp-pose error through the servo model; writes docs/TRAJECTORIES.md
python scripts/run_planning.py                # collision-aware planning executed with contacts, development seeds; writes docs/PLANNING.md (about 10 minutes)
python scripts/run_planning.py --seeds 20     # quicker
python scripts/run_perception.py              # rendered-image perception and the whole system on development seeds; writes docs/PERCEPTION.md (about 25 minutes)
python scripts/run_perception.py --seeds 20   # quicker
python scripts/run_integration.py             # configurations C0, A1, A2, A3 with failure categories and the gripper test; writes docs/INTEGRATION.md (about 15 minutes on two cores)
python scripts/run_integration.py --seeds 20  # quicker
python scripts/run_benchmark.py --set dev --seeds 20      # dry run of the 15 cells on development seeds (about 4 minutes)
python scripts/run_error_analysis.py ofat --seeds 100  # one assumption at a time on development seeds, 3,600 episodes (about 45 minutes)
python scripts/run_error_analysis.py report             # docs/ERROR_ANALYSIS.md, docs/SIM2REAL_GAP.md, docs/figures/degradation_curve.png
python scripts/run_calibration_experiment.py run --seeds 100  # stiffness-knowledge experiment on development seeds, 2,000 episodes (about 30 minutes)
python scripts/run_calibration_experiment.py report     # docs/CALIBRATION_EXPERIMENT.md
python scripts/run_benchmark.py --set heldout --report-only  # rebuild docs/BENCHMARK.md from results/heldout/episodes.csv (the held-out run itself is spent)
python scripts/render_episodes.py                      # the three clips of docs/media/ (about 2 minutes; needs ffmpeg)
python scripts/run_interaction_experiment.py run --seeds 100  # pairs of assumptions on development seeds, 3,600 episodes (about 1 hour)
python scripts/run_interaction_experiment.py report     # docs/INTERACTION_EXPERIMENT.md
python scripts/audit_documents.py                       # check that the figures quoted in the hand-written results documents come from generated documents or the results files
```

### CAD reference model (optional)

The reference model needs two more packages. It builds the eight parts (base, turret, upper arm, forearm, wrist bracket, gripper body, finger, pinion), runs the stack, footprint, assembly-path and interference checks, writes `reports/cad_build.md` and exports STEP and STL files to `cad/generated/`:

```bash
pip install -r requirements-cad.txt
python scripts/build_cad.py
python scripts/draw_sheets.py        # dimensioned drawing sheets in docs/figures/
python scripts/render_assembly.py    # assembly renders in docs/figures/
python scripts/topology_study.py     # plate stiffness, fatigue and lightweighting study (about 20 minutes)
```

`python scripts/build_cad.py --compare FOLDER` compares STEP files exported from the Fusion 360 master with the reference model. The servo outlines are provisional; see `docs/SERVO_SPECS.md`. Once the servos are measured, `--servo-csv cad/servo_measurements.csv` and `--micro-csv cad/micro_servo_measurements.csv` rebuild everything from the measured values.

## Repository layout

Directories marked *planned* are created as the work reaches them.

```
README.md                This file
requirements.txt         Pinned dependencies of the simulation (mujoco, numpy)
requirements-dev.txt     Pinned dependencies of the analysis scripts and the tests (adds scipy, matplotlib, pytest)
REPRODUCING.md           One command per result, which documents are generated, what was and was not rerun on a clean checkout
pytest.ini               Test configuration (puts src/ on the import path)
.github/workflows/       Continuous integration (tests, audits, regeneration of the generated documents); written but not yet run on GitHub
LICENSE                  PolyForm Noncommercial 1.0.0 for code and documents
LICENSE-CAD.md           CC BY-NC 4.0 notice for CAD, STL and design documents
docs/REQUIREMENTS.md     Testable requirements and their verification status
docs/PROTOCOL.md         Evaluation protocol (frozen by the git tag protocol-v1)
docs/DESIGN.md           Arm design and torque analysis
docs/SERVO_SPECS.md      Servo values, sources and open conflicts
docs/CAD_SPEC.md         Dimensioned specification of CAD parts 1 and 2 (base, turret, links; wrist and gripper)
docs/FUSION_GUIDE.md     Step-by-step Fusion 360 build of CAD parts 1 and 2 and the export check
docs/TOPOLOGY_STUDY.md   Topology optimisation assessed for the printed parts, and the decision
docs/TRAJECTORIES.md     Generated reachability and grasp-pose error of the pick-and-place plans through the servo model
docs/PLANNING.md         Generated results of the collision-aware planner executed with contacts on development seeds (S1, S2, the A3 baseline, clearance sensitivity)
docs/ACTUATORS.md        Actuator recommendation and torque margins of the candidates
docs/ARM_MASS_PROPERTIES.md  Generated mass, centre of mass and gravity torque of the arm (M-03)
docs/PERCEPTION.md       Generated accuracy of the image-based estimate, the whole-system results (A2, k = 0, 1, 2) and the F-04 error budget
docs/INTEGRATION.md      Generated results of the integrated pick-and-place (C0, A1, A2, A3), the failure categories, the secondary metrics and the gripper test (F-04, F-07)
docs/BENCHMARK.md        Generated results of the held-out benchmark: 15 cells of 500 episodes, Wilson intervals, prespecified comparisons, failure categories, secondary metrics
docs/RESULTS.md          Findings and hypotheses read from the benchmark tables and the error analysis
docs/REPORT.md           Short report of the whole project for a reader who has not seen the repository
docs/BUILD_DECISION.md   Staged build decision with gates fixed before any measurement, unknowns and risks
docs/LIMITATIONS_ETHICS.md  Limitations of the evidence, safety if the arm is built, legal and ethical points
docs/ERROR_ANALYSIS.md  Generated, exploratory: success against randomisation scale, what separates failures (held-out rows), one-assumption-at-a-time runs
docs/SIM2REAL_GAP.md     Generated sim-to-real gap table: nominal value, sensitivity and the measurement that would replace it, for each assumption
docs/INTERACTION_EXPERIMENT.md  Generated, exploratory: pairs of assumptions against the same two alone, with predictions written before the run
docs/CALIBRATION_EXPERIMENT.md  Generated, exploratory: success of the randomised cells R2 and R4 when the gravity feed-forward is given a measured servo stiffness (Day 13)
docs/media/              Rendered clips of three episodes (GIF and MP4; a demonstration)
docs/figures/            Dimensioned drawing sheets (1 to 5), assembly renders of the arm and the tool, and an example of the perception
scripts/                 Command-line entry points (environment check, design study, design check, document audits, CAD build and drawings, MJCF build, runners of the integration, benchmark, error analysis and calibration experiment)
src/robo_arm_mjcf/       Library code (kinematics, statics, servos, gripper, design study, load sharing, CAD parameters and
                         reference model of part 1 (cad_params, cad_parts) and part 2 (tool_params, cad_tool),
                         mass tables (cad_mass), parameter table (arm_parameters), MJCF generator (mjcf_build),
                         servo behaviour (servo_model), actuator candidates (actuator_options),
                         whole-arm IK (ik), trajectories and their execution (trajectory),
                         scenarios of the protocol (scenario), physics and planning scenes (scene),
                         RRT-Connect planner (planner), episode execution and success criteria (episode),
                         overhead camera model and calibration error (camera), estimator of the cube and obstacle poses (perception),
                         one episode of the whole system and the protocol configurations (system),
                         failure taxonomy (failure), statistics (stats), results rows and configuration hash (results),
                         domain randomisation of the assumption register (randomisation),
                         plane-stress finite elements and topology optimisation)
sim/                     Generated robo_arm.xml and one STL mesh per part in its body frame
tests/                   Unit and integration tests
reports/                 Generated reports, never overwriting hand-written docs
results/design/          Summary CSV of the design study (full sweeps are regenerated, not stored)
cad/                     Servo measurement tables (MG996R and micro servos), print notes, generated STEP and STL of the reference model, mass_properties*.csv and arm_parameters.csv (the pipeline inputs; the Fusion 360 master is planned)
requirements-cad.txt     Optional dependencies for the CAD reference model and the topology study (cadquery, matplotlib, scipy)
results/topology/        Summary CSV of the topology study
results/                 Per-episode results CSVs (integration_dev.csv and the gripper test rows are regenerated by scripts/run_integration.py and not stored)
results/analysis/        ofat_dev.csv (Day 12), calibration_dev.csv (Day 13) and interaction_dev.csv (Day 15): exploratory runs on development seeds
results/heldout/         The held-out run: FREEZE.json (code, parameter and cell hashes), episodes.csv (7,500 rows), DONE.json. Never regenerate; see docs/PROTOCOL.md section 9
```

## Method principles

- **Fixed protocol before results.** Metrics, scenario families, seeds and ablations are in `docs/PROTOCOL.md`. Development seeds are used for all tuning. The held-out seeds are run once per configuration.
- **Reproducible by command.** One documented command per reported result, pinned software versions, and deterministic seeding.
- **Assumptions are explicit.** Servo and friction parameters are unmeasured modelling assumptions, listed in an assumption register with ranges and the measurement that would replace each.
- **Honest reporting.** Every configuration is reported with its confidence interval whatever the outcome. Hypotheses are kept apart from findings.

## Plan

| Day | Focus | Status |
|---|---|---|
| 1 | Environment, requirements, evaluation protocol | done |
| 2 | Kinematic and torque design in Python | done (design decisions confirmed 2026-10-26) |
| 3 | CAD part 1: base, shoulder, links | reference model and drawings done; Fusion 360 master and servo measurements pending |
| 4 | CAD part 2: wrist, gripper, mount interface | reference model, drawings and checks done; Fusion 360 master and micro servo measurements pending |
| 5 | CAD-to-MuJoCo pipeline | done for the reference model (mass, centre, kinematics and stability tests); Fusion export comparison pending the Fusion master |
| 6 | Simulation model with servo behaviour | done (servo model, actuator recommendation; parameters unmeasured) |
| 7 | Inverse kinematics and trajectories | done (IK, plans through the servo model; grasp height error open until A-15 is measured) |
| 8 | Collision-aware planning | done (RRT-Connect, physics scene, success criteria on development seeds; held-out seeds untouched) |
| 9 | Perception | done (rendered overhead image, model-fit estimator, whole system on development seeds; real camera error unmeasured) |
| 10 | Integrated pick-and-place | done (failure classifier, secondary metrics, statistics, results rows, determinism test, gripper test; development seeds only) |
| 11 | Held-out benchmark | done (15 cells x 500 episodes run once on the held-out seeds, frozen and guarded; C0 500/500 in S1 and S2, lowest cell R4 S2 49.6 %) |
| 12 | Ablations and domain randomisation | done (the ablations and randomised cells ran on Day 11; Day 12 is the exploratory error analysis, one-assumption-at-a-time runs on development seeds and the sim-to-real table) |
| 13 | Optional module (grasp-type experiment or a thin ROS 2 wrapper) | done in part (a stiffness-calibration experiment on development seeds; the grasp-type experiment and the ROS 2 wrapper were not done) |
| 14 | Documentation, report, build-decision document | done (report, staged build decision, limitations and ethics, REPRODUCING.md, document audit; no hardware, no Fusion 360 master) |

## Limitations

- Simulation only. Success rates in simulation do not predict success on a real arm.
- Servo, friction and camera parameters are assumptions until measured on hardware.
- The CAD design follows a common topology (a serial arm of revolute joints). What this project contributes is the pipeline and the benchmark, not a new arm kinematics.
- The arm is a hobbyist and research prototype. It is not intended for safety-critical or medical use.

## Licence

This project is source-available, not open source. Code and documents are licensed under the PolyForm Noncommercial License 1.0.0 (`LICENSE`). CAD files, STL files and design documents are licensed under CC BY-NC 4.0 (`LICENSE-CAD.md`). You may read, run, modify and share the material for noncommercial purposes, including personal study, research and education. Commercial use needs a separate licence from the author, who can be contacted through the GitHub profile hosting this repository. The arm is designed from scratch. Third-party dimensions, such as servo datasheet values, are used with their sources recorded.

## Author

Nicholas Ssendikwanawa, biomedical engineer. Admitted to the MSc Robotics Engineering programme at Aalborg University.
