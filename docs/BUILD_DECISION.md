# BUILD_DECISION

Status: **07/11/2026, hand-written.** Decides what to do after the simulation phase (`docs/REQUIREMENTS.md` section 2: the build decision is made after the simulation phase). Every number below is in a generated document (`docs/BENCHMARK.md`, `docs/INTEGRATION.md`, `docs/CALIBRATION_EXPERIMENT.md`, `docs/SIM2REAL_GAP.md`) or in the design documents it cites (requirement R-05, checked by `scripts/audit_documents.py`). All results are simulation results with assumed servo, friction, mass and camera parameters. Nothing has been built or measured on hardware.

## Decision

**Conditional go, in stages. Do not order the whole arm yet.** Build and measure the cheapest things first (Stage 0 and Stage 1) and let the measurements decide whether to print the full arm (Stage 2). The simulation says the design is worth testing. It does not say the arm will work.

This is a recommendation. It rests on the evidence in section 1 and on the unknowns in section 4 and it should be revised when a gate result comes in.

## 1. What the simulation supports and what it does not

**For building.**

* The full system, with the nominal assumptions, put the cube in the target in 500 of 500 held-out episodes in both scenario families (100.0 %, 95 % Wilson interval 99.2 to 100.0). Perception, planning, the servo model and the gripper work together in simulation (`docs/BENCHMARK.md`, Table 1).
* Over the range of the assumption register (randomisation scale k = 1, every unmeasured parameter drawn from its range, camera included) the success rate was 99.0 % in S1 and 94.2 % in S2. So if the real servos fall inside the ranges I assumed, the design loses few episodes (about 1 in 100 in S1 and 6 in 100 in S2).
* The cycle time was 7.5 s (S1) and 8.1 s (S2) at the median and the median placement error was 2.8 mm (S1) and 3.4 mm (S2) at nominal values (Table 4). These are simulation values at nominal parameters for one object (a 30 mm cube) and say nothing about other objects.
* The torque margin of the shoulder holds at nominal: utilisation 0.596 with the reference-model masses (limit 1.0, requirement F-03).

**Against building or reasons for caution.**

* **The assumptions are unmeasured.** At k = 2, twice the register's distance from nominal, success fell to 62.2 % (S1) and 49.6 % (S2). The register is my estimate of how far a real hobby servo can be from its datasheet. I do not know that it is wide enough. The figures at k = 2 are an extrapolation.
* **The assumptions interact.** Each of the single assumptions moved to its k = 2 range lost few episodes alone, but the thirteen plant assumptions together lost 20 of 100 (S1) and 37 of 100 (S2) on development seeds (`docs/ERROR_ANALYSIS.md`). Measuring one parameter well does not make the others safe.
* **Requirement F-03 fails in the worst combined case** (weak servos, 4.8 V supply, 30 % heavier arm: utilisation 1.227). I have not shown that the real servos are better than that case.
* **Requirement F-07 is not met under the servo model.** In the dynamic episodes the gripper pads were below 3 mm above the table in 17.2 % of 1,050 grasps (`docs/INTEGRATION.md`). No episode failed because of it, but it is a margin I do not have.
* **The CAD is a scripted reference model, not the Fusion 360 master.** Twenty-one servo dimensions are provisional, the bearings (6806-2RS) are not confirmed obtainable and no print service is chosen, so the print volume, material and tolerance are assumptions (`cad/PRINT_NOTES.md`).
* **The simulation does not model** printed-part flexure, servo-to-servo variation, supply voltage sag, real lighting or the friction of the real table (`docs/SIM2REAL_GAP.md`).

## 2. What a measurement is worth (the reason for the stages)

The error analysis and the calibration experiment (both exploratory, development seeds) say which measurements to make first.

* Alone, the assumptions that lost most episodes at k = 2 were the camera (A-09, A-10), the position-loop stiffness (A-15), the deadband (A-04) and the usable torque (A-01). Friction and object mass lost none (`docs/SIM2REAL_GAP.md`).
* A gravity feed-forward that knows the stiffness raised the success rate at k = 2 from 61 % to 71 % (both families together, 200 episodes per row) when the stiffness was measured to within 25 % and the same with the exact value (`docs/CALIBRATION_EXPERIMENT.md`, Table 3). A 50 % error gave 66 %, which cannot be told from no measurement. So a lever, a kitchen scale and a protractor are enough for the most useful single parameter.
* About 10 of the 39 points lost at k = 2 are recovered this way. The rest comes from the other assumptions, which the stiffness does not touch.
* The pair experiment (`docs/INTERACTION_EXPERIMENT.md`, exploratory) found that the deadband (A-04) loses far more episodes together with the camera error or the backlash (A-05) than the two lose separately. So the deadband and backlash tests of Stage 0 and the camera calibration of Stage 3 should be read together: a camera error that is tolerable alone may not be tolerable with a deadband at the upper end of its range. This is a simulation result at k = 2, not a measured effect.

A rough bench measurement is therefore worth making before any money goes into printing and it turns the first hardware result into something that can be compared with the simulation: the measured value replaces an assumption, the experiments are rerun with it and the result is reported with the date and method.

## 3. Stages and gates

Each gate has a pass criterion fixed here, before any measurement, so that the outcome cannot be read afterwards to suit the wish to build. A gate result goes into `docs/SIM2REAL_GAP.md` with the date and method.

| Stage | What | Needs | Pass criterion | If it fails |
|---|---|---|---|---|
| 0 | Bench measurements with the four MG996R already in stock (and the micro servos once bought): usable travel, holding torque at 6 V, deadband and backlash, speed, latency, stall and running current, the stiffness lever test, mass (`docs/SERVO_SPECS.md`, "Bench measurements to make when the servos arrive") | calipers, kitchen scale, a lever, a protractor, a multimeter, a phone for slow-motion video, a regulated 6 V supply of at least 5 A | Usable travel at least 110 degrees (F-05). Usable torque at least 0.4 of the datasheet stall torque, the low end of the register (A-01). Stiffness (A-15) and deadband (A-04) inside the register ranges (2.5 to 15 degrees and 0 to 1.5 degrees). Supply holds 6.0 V at the measured peak current | Rerun the simulation with the measured values before deciding anything. Outside the register is not a reason to stop, it is a reason to re-estimate the success rate (the cells R1 to R4 give a first idea) and to change the design where it helps |
| 1 | Print the clearance coupon (`cad/PRINT_NOTES.md`) and measure the real MG996R, MG90S and SG90 outlines. Choose the print service and confirm the bearings | print service quote, calipers, bearings | Servo pockets fit at a clearance chosen from the coupon. Bearings 6806-2RS (or 61806) obtained or another size chosen and the J1 stack redone. Part limits fit the service's build volume (P-01) | Change the parameter table and rebuild with `scripts/build_cad.py` and `scripts/build_mjcf.py`. The tests compare the result with the CAD tables |
| 2 | Print and assemble the whole arm, drive it open loop with the servo commands the simulation uses, from a laptop-side script and measure the grasp-height clearance of the pads (F-07) before closing the loop | the printed arm, an ESP32 and the supply of Stage 0 | The tool reaches the ten grasp poses of the design within 5 mm, with the pads at least 3 mm above the table in at least 90 % of grasps. The first 20 pick-and-place trials on the real cube are filmed and every failure is classified with the taxonomy of `docs/PROTOCOL.md` section 7 | Do not add the camera. Go back to the stiffness and deadband measurements, trim the feed-forward as in the calibration experiment and repeat |
| 3 (only after 2) | Overhead camera and the perception of `src/robo_arm_mjcf/perception.py` on the real scene | a fixed camera 450 mm above the table or a rescaled equivalent | Cube position error along the jaw axis below 3.5 mm (95th percentile over 50 images), the budget that remains after the servo error (requirement F-04, `docs/PERCEPTION.md`) | Calibrate with a printed target (A-09) before judging the estimator |

The 3 mm of Stage 2 is requirement F-07 and the 3.5 mm of Stage 3 is the perception budget of F-04. The 5 mm reach tolerance and the 90 % of Stage 2 are my choices, a margin I find acceptable for a first build, not values derived from a model. They can be changed before the stage starts, not after.

## 4. What has not yet been chosen/checked/acquired

| Item | Status | Needed for |
|---|---|---|
| Quote from a print service for the eight parts and the coupon, with build volume, materials, tolerance and delivery time | no service chosen | Stage 1 |
| Price and availability of 2 MG90S (positional, not continuous rotation), 1 SG90, 2 bearings 6806-2RS, M4 and M2 screws, M4 nuts | not checked | Stage 1 |
| A regulated 6 V supply of at least 5 A, fused, with a common ground to the ESP32 | none owned | Stage 0 |
| A multimeter, calipers, a kitchen scale | tools are "none beyond improvised" and a multimeter is needed before any powered test (`docs/REQUIREMENTS.md` section 5) | Stage 0 |
| Camera for Stage 3 (resolution, mounting, lighting) | not chosen | Stage 3 |

## 5. Where the simulation work stands on its own

The repository is complete as a simulation study without any hardware: a design analysis, a CAD-to-MuJoCo pipeline with tests, a servo model, planning and perception, a pre-registered benchmark run once on held-out seeds, an error analysis and a sim-to-real table. If the build stalls at Stage 0 or 1, the study is not weakened. The honest statement is that it is simulation only. A single measured parameter that replaces an assumption (the stiffness, Stage 0) and a rerun of the experiments with it is a smaller and more credible hardware result than a half-built arm.

## 6. Risks of building

* **Electrical and thermal.** Each MG996R can draw 2.5 A when stalled (`docs/SERVO_SPECS.md`). A supply without current limiting or fuses can overheat wiring or a stalled servo. Never power the servos from the ESP32 or a laptop USB port. See `docs/LIMITATIONS_ETHICS.md`.
* **Mechanical.** The arm weighs 528.3 g (`docs/ARM_MASS_PROPERTIES.md`) and has pinch points at the shoulder and the gripper. Test with the arm clamped and the workspace clear.
* **Schedule.** Each print iteration costs a delivery round trip (`docs/REQUIREMENTS.md` section 5). The first order should therefore include the coupon and the parts most likely to need a second try.
* **Scope.** A product for industry or government is a much larger step than this arm. Nothing here is evidence about reliability over thousands of cycles, safety certification or cost, see `docs/LIMITATIONS_ETHICS.md`.

## 7. What would change this decision

* **Towards a full build:** Stage 0 inside the register and Stage 1 passed, with a print service and parts available at an acceptable price.
* **Towards stopping at simulation:** the measured stiffness, deadband or torque far outside the ranges (for example a usable torque below the 0.4 end of the register, where the shoulder utilisation of requirement F-03 is already 0.894) or a supply and parts cost beyond the budget or a deadline that leaves no room for a print iteration.
* **Towards a redesign before building:** Stage 0 shows the shoulder pair does not share load (A-11 below 0.6, `docs/DESIGN.md` section 9) or Stage 2 shows the pads below 3 mm in more than 10 % of grasps.