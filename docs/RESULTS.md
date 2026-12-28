# RESULTS

Status: **Held-out benchmark and error analysis.** This document reads the generated tables of `docs/BENCHMARK.md`. Every number below is in those tables (requirement R-05). Findings (what the tables show) and hypotheses (why) are kept apart, as `docs/PROTOCOL.md` section 10 requires. All results are from simulation with assumed servo, friction, mass and camera parameters. No hardware validation exists.

## What was run

The 15 cells of `docs/PROTOCOL.md` section 4, 500 episodes each, on the held-out seeds 10000 to 10499, once (7,500 episodes, 98 minutes on two cores). The protocol tag, the code hash, the parameter table, the model, the meshes and the 15 cell hashes were frozen in `results/heldout/FREEZE.json` before the run. The runner refuses a changed code base or a second run. Every row is in `results/heldout/episodes.csv`.

## Findings

1. **The full system (C0) succeeded in 500 of 500 episodes in S1 and in 500 of 500 in S2** (95 % Wilson interval 99.2 to 100 %). The development seeds gave 150 of 150 in both families, so the held-out seeds, which the tuning never saw, show no sign that the planner clearance or the image thresholds were fitted to the development seeds.
2. **Servo non-idealities and perception noise did not cost a single episode at nominal values.** A1 (no latency, backlash, deadband, quantisation) and A2 (true poses) also succeeded 500 of 500 in both families, so the paired differences against C0 are exactly 0.0 points and the bootstrap intervals have zero width. That is a statement about these 500 seeds at nominal parameters: all 500 pairs agree. It is not a measured effect size of zero. The placement error is not smaller without the imperfections (S1 median 2.8 mm in C0, 3.4 mm in A1).
3. **Collision-aware planning accounts for nearly all of the success in S2.** A3 (straight joint-space transfer, no collision checking) succeeded in 5 of 500. The difference against C0 is -99.0 points (interval -99.8 to -98.0) and all 495 failures are in the category `collision`.
4. **Success falls as the assumptions move away from nominal (R1 to R4) and it falls faster in S2 than in S1.** S1: 100.0, 99.0, 86.6 and 62.2 % at k = 0.5, 1, 1.5, 2, S2: 99.8, 94.2, 72.8 and **49.6 %**. The lowest cell, R4 S2, is below 50 % and is reported as it is. At k = 1, the range of the assumption register, 99.0 % (S1) and 94.2 % (S2) of the episodes succeed.
5. **What fails changes with k.** In S1 the failures are `grasp_failure` (147 of 189 at k = 2), `placement_error` (26) and `drop_in_transit` (16), with no collision. In S2 collisions come in (87 of 252 at k = 2, 22 of 29 at k = 1) beside grasp failures (136). No failure is `perception_failure` or `planning_failure` in any cell and none is `timeout`.
6. **Instabilities were rare.** Two episodes in R4 S2 (seeds 10254 and 10377, 0.4 % of the cell) ended as `sim_instability`. The 1 % threshold of section 9, rule 6, was not reached in any cell, so no reserve-seed investigation was triggered. They count as failures. **Unclassified failures: 0 of 1,174.**
7. **Cost.** The median episode takes 1.5 s of wall-clock time (largest 2.9 s) with software rendering. The benchmark fits the 8 hour budget by a factor of five.
8. **Perception.** Where the cube was found (every episode), the median position error is 0.09 mm in C0, 1.7 mm in R1 and 6.6 mm in R4 S1 (Table 4): the camera perturbation of A-09 and A-10 is what grows with k and at k = 2 its 95th percentile (14.7 mm in S1) is close to the 15 mm tolerance of the perception_failure category.

## What the error analysis adds (exploratory, `docs/ERROR_ANALYSIS.md`, `docs/SIM2REAL_GAP.md`)

No held-out episode was run. The held-out rows (the draws of every episode recomputed from its seed) were read and 3,600 new episodes were ran on development seeds 0 to 99 with one group of assumptions randomised at k = 2. None of it is a prespecified comparison.

1. **Which quantities separate failures from successes in the randomised cells (association).** In both families the strongest are the deadband (A-04), the camera rotation (A-09) and a servo stiffness away from nominal in either direction (A-15) and in S2 also the usable torque (A-01). The friction (A-07) and the object mass (A-08) do not rank. Interval and odds ratios are in Tables L-S1 and L-S2 of `docs/ERROR_ANALYSIS.md`. The quantities are correlated, so single coefficients are not stable.
2. **Alone, no single assumption does much at k = 2** (controlled runs, 100 episodes per cell, development seeds). Lost episodes out of 200 (S1 and S2 together): camera (A-09, A-10) 11, A-15 9, A-04 8, A-01 5, A-13 1, A-05 1. The other eight lose none, friction included. Moving the friction or the object mass over their whole k = 2 range changes nothing here.
3. **Together they are much worse than apart.** The thirteen plant assumptions randomised together lose 20 of 100 episodes in S1 and 37 of 100 in S2, against 1 and 23 added up one by one. With the camera as well, 34 and 44 are lost. The interaction is the finding that matters for hardware: a single well-measured parameter does not make the rest safe.
4. **A feed-forward that knows the true stiffness recovers about half of the plant-assumption loss** (S1 20 to 9 lost, S2 37 to 27, same seeds). The gravity feed-forward is the only place where the controller uses the plant's stiffness, so a stiffness different from the nominal one, which the nominal controller does not know, accounts for a large part of the loss from A-15 and A-01 in the combination. This supports the reading of F-07 (the servo sag eats the pad clearance).
5. **The hypothesis about friction was wrong in part.** I guessed that low friction, torque and gripper force drove the grasp failures. Friction alone costs nothing, torque alone costs 5 of 200 episodes and deadband and camera rotation, which I had not named, separate failures best. The hypotheses below were not tested.

## What the calibration experiment adds (exploratory, `docs/CALIBRATION_EXPERIMENT.md`)

No held-out episode was run. On development seeds 0 to 99 (200 episodes per row, both families) the cells R2 and R4 were rerun with the gravity feed-forward given a bench-measured stiffness instead of the nominal one.

1. **A stiffness measured to about 25 % is as good as an exact one for this controller.** At k = 2 the success rate rises from 61 % (nominal) to 71 % (25 % error), 72 % (10 %) and 71 % (exact). 50 % error gives 66 %, which cannot be told from nominal (+19 / -10 episodes, p = 0.14). At k = 1: 94 % to 96 to 97 %.
2. **It is worth about 10 of the 39 points lost at k = 2.** The rest is the deadband, the usable torque, the camera and their interaction, none of which the feed-forward touches.
3. **Failures move.** With the exact stiffness the grasp failures and collisions fall and `drop_in_transit` rises (3 to 12 at k = 2): the episodes saved early are lost later.

## What the interaction experiment adds (exploratory, `docs/INTERACTION_EXPERIMENT.md`)

The experiment ran 3,600 new episodes on development seeds 0 to 99 at k = 2: all 15 pairs of the six assumptions that lost something alone (A-01, A-04, A-05, A-13, A-15, camera) and three control pairs, each compared with the two single runs on the same seeds. Four predictions were written in the script before any episode ran.

1. **Pairs do interact, but mostly through the deadband.** All 6 of the pairs among A-01, A-04, A-15 and the camera lose more new episodes than they rescue (P1 supported). Only two stand clearly apart from chance: A-04 with the camera loses 47 of 200 against 19 lost by one or the other alone (excess +28, p < 0.001) and A-04 with A-05 (deadband and backlash) loses 27 against 9 (+18, none rescued, p < 0.001). The other pairs have excesses of +10 or less and none of them reaches p < 0.05 alone (the nearest is A-15 with the camera, p = 0.052), so I do not read them one by one.
2. **The stiffness is not the hub I predicted** (P3 not supported). The two largest excesses involve the deadband. A-04 with A-15 has an excess of +5. The result that the stiffness is the most valuable single measurement stands, since it was a different question (what a measurement of it is worth), but the interactions point at the deadband.
3. **The controls lose nothing** (P2 supported): 0 of 200 for each of the three pairs.
4. **P4 failed as written and was badly posed.** The pair A-04 with the camera loses 24 of 100 in S1, more than the 20 of the thirteen plant assumptions together. But those thirteen keep the camera nominal and the like-for-like figure with the camera is 34 of 100 in S1. Among pairs without the camera the largest loss is 15 of 100 in S1 and 19 of 100 in S2, below the 20 and 37 of the thirteen together, so pairs alone do not reach the loss of the full set. This last reading was made after the result.

## Hypotheses still open

* Why the combination compounds: the pair experiment (above) found that the deadband interacts with the camera error and with the backlash. A plausible mechanism, not tested, is that the deadband and the backlash are dead zones that keep the servo from correcting a small position error, so a camera offset or a backlash that would be harmless alone is passed on to the tool in full. A test would measure the tool error of the pair directly, not only the outcome. The earlier guess about a softer servo, a deadband and a lower torque adding up is not supported by the pairs with A-01 and A-15, whose excesses were small.
* The extra loss in S2 beyond S1 is probably the tracking lag and sag at the 12 mm obstacle clearance (Table 3 of `docs/PLANNING.md`). A-15 alone loses 9 of 100 in S2 and 0 in S1, which points the same way.
* The zero difference of A1 and A2 against C0 at nominal values is consistent with this: deadband (A-04) and the camera (A-09, A-10) cost episodes only when moved well away from nominal.

## Limits

* The assumptions of `docs/PROTOCOL.md` section 8 are unmeasured. The success rates are conditional on them.
* The ranges for k above 1 are extrapolations beyond the register. The physical floors in `randomisation.LIMITS` are active there.
* The planner and the gravity feed-forward are nominal and the plant is randomised, a design choice recorded in the protocol amendment log. A controller that estimated its plant would do better (The stiffness part of this was measured: about 10 points at k = 2).
* 500 seeds give a 95 % interval of about 0.8 points at 100 %, differences smaller than a few points between two cells in the 90 to 100 % range cannot be told apart.
* The controlled runs use development seeds 0 to 99 and 100 episodes per cell: an interval for 5 failures in 100 episodes is 2 to 11 %. The one-at-a-time effects are measured at k = 2, an extrapolation beyond the register.
* The held-out seeds are now spent: a defect found later that changes these results means rerunning the affected cells on the reserve seeds and both sets stay in the repository (section 9, rule 5).