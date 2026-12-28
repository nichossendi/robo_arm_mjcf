# REPRODUCING

Status: **Day 14 (2026-11-07).** One documented command for each reported result (requirement R-01). Run every command from the repository root. Times are for a two-core laptop-class machine with software rendering; they are what I saw, not guarantees.

## Environment

Python 3.10, MuJoCo 3.16.0, NumPy 2.2.6, CPU only (requirement S-07; the author's machine is macOS on Apple silicon, the held-out run was made in a Linux container with software EGL, Python 3.10.20).

```bash
conda create -n robo_env python=3.10
conda activate robo_env
pip install -r requirements-dev.txt     # mujoco, numpy, plus scipy, matplotlib and pytest for the analysis scripts and the tests
pip install -r requirements-cad.txt     # only for scripts/build_cad.py and scripts/build_mjcf.py (without --no-export): adds CadQuery
python scripts/verify_mujoco.py         # environment check, ends with OVERALL: PASS
python -m pytest -q                     # 537 tests, about 3 to 4 minutes
```

The same seed, configuration and software versions give identical episode outcomes on the same machine (R-02, `tests/test_results.py`). On another machine or MuJoCo build the physics may differ in the last digits; the stored held-out rows are from the machine named in `results/heldout/FREEZE.json`.

## Commands by result

"Regenerates" means the command rebuilds the document from the stored results files without running episodes; I ran these on a clean copy of the repository on Day 14 and the output was byte-identical to the committed file. "Runs" means the command runs the simulation; those were run when the document was written and were not all repeated on Day 14.

| Result | Command | Time | Output | Kind |
|---|---|---|---|---|
| Design study (topologies, link lengths, torque) | `python scripts/design_study.py` (`--small` for a smoke run) | not timed | `reports/design_study.md`, `results/design/` | runs |
| Check of one design against F-02 and F-03 | `python scripts/check_design.py --topology dual_shoulder --L1 140 --L2 140 --L3 130 --z0 90 --x-centre 150` | seconds | printed | runs |
| Numbers in `docs/DESIGN.md` against the code | `python scripts/audit_design_doc.py` | seconds | printed, 84 claims | checks |
| Actuator margins at the worst pose | `python scripts/actuator_options.py` | seconds | printed | runs |
| Topology study of the plates | `python scripts/topology_study.py` (`--quick` for a short version) | about 20 minutes | `reports/topology_study.md`, `results/topology/`, `docs/figures/` | runs |
| Reference CAD model, checks, STEP and STL | `python scripts/build_cad.py` (needs `requirements-cad.txt`) | about 1 minute | `cad/generated/`, `reports/cad_build.md` | runs |
| Drawing sheets and assembly renders | `python scripts/draw_sheets.py`, `python scripts/render_assembly.py` | seconds | `docs/figures/` | runs |
| MJCF from the CAD tables and meshes | `python scripts/build_mjcf.py` (`--no-export` without CadQuery) | seconds | `sim/robo_arm.xml`, `docs/ARM_MASS_PROPERTIES.md` | runs |
| Reachability and grasp-pose error through the servo model | `python scripts/run_trajectories.py` | not timed | `docs/TRAJECTORIES.md` | runs |
| Collision-aware planning with contacts | `python scripts/run_planning.py` (`--seeds 20` quicker) | about 10 minutes | `docs/PLANNING.md` | runs |
| Rendered-image perception and the whole system | `python scripts/run_perception.py` (`--seeds 20` quicker) | about 25 minutes | `docs/PERCEPTION.md`, `docs/figures/perception_example.png` | runs |
| Integrated pick-and-place, failure taxonomy, gripper test | `python scripts/run_integration.py` (`--seeds 20` quicker) | about 15 minutes | `docs/INTEGRATION.md` | runs |
| Dry run of the 15 benchmark cells on development seeds | `python scripts/run_benchmark.py --set dev --seeds 20` | about 4 minutes | `results/benchmark_dev/` | runs |
| **Held-out benchmark tables** | `python scripts/run_benchmark.py --set heldout --report-only` | seconds | `docs/BENCHMARK.md` | regenerates from `results/heldout/episodes.csv` |
| Error analysis and sim-to-real table, part 3 (new episodes) | `python scripts/run_error_analysis.py ofat --seeds 100` | about 45 minutes | `results/analysis/ofat_dev.csv` | runs |
| Error analysis, sim-to-real table and degradation figure | `python scripts/run_error_analysis.py report` | seconds | `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`, `docs/figures/degradation_curve.png` | regenerates |
| Stiffness-knowledge experiment | `python scripts/run_calibration_experiment.py run --seeds 100` | about 30 minutes | `results/analysis/calibration_dev.csv` | runs |
| Its tables | `python scripts/run_calibration_experiment.py report` | seconds | `docs/CALIBRATION_EXPERIMENT.md` | regenerates |
| Rendered clips of three episodes | `python scripts/render_episodes.py` (needs ffmpeg) | about 2 minutes | `docs/media/` | runs |
| Pairs of assumptions, new episodes | `python scripts/run_interaction_experiment.py run --seeds 100` | about 1 hour | `results/analysis/interaction_dev.csv` | runs |
| Its tables and verdicts | `python scripts/run_interaction_experiment.py report` | seconds | `docs/INTERACTION_EXPERIMENT.md` | regenerates |
| Figures quoted in the hand-written documents | `python scripts/audit_documents.py` | seconds | printed | checks |

**The held-out run cannot be repeated.** The 7,500 episodes were run once on the seeds 10000 to 10499 (98 minutes). `scripts/run_benchmark.py --set heldout` refuses to run when `results/heldout/DONE.json` exists, when the code, parameters, model, meshes, protocol or runner differ from `results/heldout/FREEZE.json`, or when `--confirm` is missing. A defect found later is investigated on the reserve seeds 20000 to 20499 (`docs/PROTOCOL.md` section 9). To check the stored rows, rebuild the tables with `--report-only` and compare.

## Which documents are generated

A document is generated when its first lines say "Generated by"; never edit those by hand (requirement D-04). They are `docs/BENCHMARK.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`, `docs/CALIBRATION_EXPERIMENT.md`, `docs/INTERACTION_EXPERIMENT.md`, `docs/INTEGRATION.md`, `docs/PERCEPTION.md`, `docs/PLANNING.md`, `docs/TRAJECTORIES.md`, `docs/ARM_MASS_PROPERTIES.md` and the files in `reports/`. `scripts/audit_documents.py` checks that the figures quoted in `docs/BUILD_DECISION.md`, `docs/LIMITATIONS_ETHICS.md`, `docs/REPORT.md` and `docs/RESULTS.md` appear in a generated document or can be recomputed from the results files; it prints a warning for a figure that appears only in a hand-written document (a threshold I chose, or a count from a development run whose per-episode file is not stored) and fails for a figure found nowhere.

## Continuous integration

`.github/workflows/tests.yml` runs the environment check, the test suite, both document audits and the regeneration of the five generated analysis documents (`git diff --exit-code` must find no change) on Ubuntu 24.04 with Python 3.10; a second job adds CadQuery and runs the CAD tests and may fail without failing the run. **It has not been run on GitHub**: it was written in a container with no access to Actions, and I ran the same commands locally in the same order. If the rendering step fails on the runner, set `MUJOCO_GL=osmesa` in the job's `env:`.

## What was and was not checked on a clean checkout

On Day 14 I unpacked the delivered files in a fresh directory and ran the environment check, regenerated `docs/BENCHMARK.md`, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md` and `docs/CALIBRATION_EXPERIMENT.md` (byte-identical to the committed files), ran the design audit and the test suite. I did not rerun the long commands (planning, perception, integration, the one-at-a-time runs, the topology study, the CAD build) on the clean copy, and the results files of the integration and benchmark dry runs are not stored in the repository, so those documents are reproduced only by running the commands. Requirement R-01 is therefore met for the held-out tables, the error analysis and the calibration experiment, and recorded as "commands documented, not all rerun" for the rest.
