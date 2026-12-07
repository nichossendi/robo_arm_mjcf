# RESULTS

Status: **(held-out benchmark).** This document reads the generated tables of `docs/BENCHMARK.md`. Every number below is in those tables (requirement R-05). Findings (what the tables show) and hypotheses (why) are kept apart, as `docs/PROTOCOL.md` section 10 requires. All results are from simulation with assumed servo, friction, mass and camera parameters. No hardware validation exists.

## What was run

The 15 cells of `docs/PROTOCOL.md` section 4, 500 episodes each, on the held-out seeds 10000 to 10499, once (7,500 episodes, 98 minutes on two cores). The protocol tag, the code hash, the parameter table, the model, the meshes and the 15 cell hashes were frozen in `results/heldout/FREEZE.json` before the run. The runner refuses a changed code base or a second run. Every row is in `results/heldout/episodes.csv`.

## Findings

1. **The full system (C0) succeeded in 500 of 500 episodes in S1 and in 500 of 500 in S2** (95 % Wilson interval 99.2 to 100 %). The development seeds gave 150 of 150 in both families, so the held-out seeds, which the tuning never saw, show no sign that the planner clearance or the image thresholds were fitted to the development seeds.
2. **Servo non-idealities and perception noise did not cost a single episode at nominal values.** A1 (no latency, backlash, deadband, quantisation) and A2 (true poses) also succeeded 500 of 500 in both families, so the paired differences against C0 are exactly 0.0 points and the bootstrap intervals have zero width. That is a statement about these 500 seeds at nominal parameters: all 500 pairs agree. It is not a measured effect size of zero. The placement error is not smaller without the imperfections (S1 median 2.8 mm in C0, 3.4 mm in A1).
3. **Collision-aware planning accounts for nearly all of the success in S2.** A3 (straight joint-space transfer, no collision checking) succeeded in 5 of 500. The difference against C0 is -99.0 points (interval -99.8 to -98.0), and all 495 failures are in the category `collision`.
4. **Success falls as the assumptions move away from nominal (R1 to R4) and it falls faster in S2 than in S1.** S1: 100.0, 99.0, 86.6 and 62.2 % at k = 0.5, 1, 1.5, 2, S2: 99.8, 94.2, 72.8 and **49.6 %**. The lowest cell, R4 S2, is below 50 % and is reported as it is. At k = 1, the range of the assumption register, 99.0 % (S1) and 94.2 % (S2) of the episodes succeed.
5. **What fails changes with k.** In S1 the failures are `grasp_failure` (147 of 189 at k = 2), `placement_error` (26) and `drop_in_transit` (16), with no collision. In S2 collisions come in (87 of 252 at k = 2, 22 of 29 at k = 1) beside grasp failures (136). No failure is `perception_failure` or `planning_failure` in any cell and none is `timeout`.
6. **Instabilities were rare.** Two episodes in R4 S2 (seeds 10254 and 10377, 0.4 % of the cell) ended as `sim_instability`. The 1 % threshold of section 9, rule 6, was not reached in any cell, so no reserve-seed investigation was triggered. They count as failures. **Unclassified failures: 0 of 1,174.**
7. **Cost.** The median episode takes 1.5 s of wall-clock time (largest 2.9 s) with software rendering. The benchmark fits the 8 hour budget by a factor of five.
8. **Perception.** Where the cube was found (every episode), the median position error is 0.09 mm in C0, 1.7 mm in R1 and 6.6 mm in R4 S1 (Table 4): the camera perturbation of A-09 and A-10 is what grows with k, and at k = 2 its 95th percentile (14.7 mm in S1) is close to the 15 mm tolerance of the perception_failure category.

## Hypotheses (not tested by this protocol)

* The fall of the success rate with k in the grasp (`grasp_failure`, `drop_in_transit`) is probably the lower friction (A-07), usable torque (A-01) and gripper force and the tool-height error from a position-loop stiffness (A-15) that differs from the nominal one the gravity feed-forward assumes (the finding on F-07 points the same way). The draws of each episode can be recomputed from the seed (`randomisation.draw`), so, it can be tested exploratorily later. It is not a prespecified comparison.
* The extra loss in S2 is probably the servo tracking lag and sag at the obstacle clearance (12 mm), which sensitivity study showed to matter.
* The zero difference of A1 and A2 against C0 may hide an effect that nominal parameters do not trigger. The randomised cells are where the ablations would differ and the protocol does not run them.

## Limits

* The assumptions of `docs/PROTOCOL.md` section 8 are unmeasured. The success rates are conditional on them.
* The ranges for k above 1 are extrapolations beyond the register. The physical floors in `randomisation.LIMITS` are active there.
* The planner and the gravity feed-forward are nominal and the plant is randomised, a design choice recorded in the protocol amendment log. A controller that estimated its plant would do better.
* 500 seeds give a 95 % interval of about 0.8 points at 100 %, differences smaller than a few points between two cells in the 90 to 100 % range cannot be told apart.
* The held-out seeds are now spent: a defect found later that changes these results means rerunning the affected cells on the reserve seeds and both sets stay in the repository (section 9, rule 5).