# ACTUATORS

Status: **02/11/2026.** Recommendation for the servos to buy, from supplier and datasheet claims, not measurements. Source code: `src/robo_arm_mjcf/actuator_options.py`, `scripts/actuator_options.py`. The torques come from the MuJoCo model of the arm (`docs/ARM_MASS_PROPERTIES.md`).

## 1. Recommendation

| Joint | Buy | Why |
|---|---|---|
| J1 yaw, J3 elbow, J2 shoulder (two) | **MG996R, metal gear**, four | The CAD pockets, the load-sharing analysis (A-11) and the torque margins were built for it. Utilisation at the worst pose is 0.43 (elbow) and 0.59 (shoulder pair) at the nominal derate. |
| J4 wrist pitch, gripper | **MG90S, metal gear** | As designed. Utilisation of the wrist is 0.007. |
| J5 wrist roll | **MG90S instead of the SG90** | The roll servo is the only one with plastic gears and it carries the grip reaction when the gripper is twisted against an object. It has the same outline, so the CAD does not change, it costs about UGX 10,000 more and the model then has one micro servo type. Mass rises by 2.9 g (13.4 against 10.5). Optional: the SG90 passes the torque check (0.129 N.m usable against 0.001 N.m needed). |
| Power | A **6 V supply that can deliver at least 12 A** for the servos, separate from the computer's supply, with a bulk capacitor (several thousand uF) at the servo rail | The MG996R datasheet gives a stall current of 2.5 A at 6 V, so four of them can ask for 10 A when they stall together. Holding current is much lower. Do not exceed 6 V on the MG996R. This is sized from the datasheet stall current, the safe side, not from a measured draw. |

**Before ordering, check the part itself.** Many MG996R listings are clones: a page in the search results sells a "plastic gear" MG996R, and the TowerPro datasheet gives a travel of only about 120 degrees (the listing says 180). The CAD and requirement F-05 already assume 120 degrees. Ask the seller for the gear material and look for the metal gears when the servo is opened or weighed (55 g listed).

## 2. Candidates compared

Static torque at the worst pose (far edge of the area, 15 mm grasp height, tool down, 50 g payload), from the model: J2 0.408 N.m, J3 0.184 N.m, J1 and J4 about zero. Utilisation is 1.5 x torque / usable torque, as in F-03. The shoulder pair is two servos at load-sharing efficiency 0.8. `python scripts/actuator_options.py` reprints the table.

| Servo | Stall at 6 V | Mass | Size mm | Travel | Feedback | Usable (derate 0.6) | Shoulder pair | Shoulder single | Elbow |
|---|---|---|---|---|---|---|---|---|---|
| MG996R | 11 kg.cm | 55 g | 40.7 x 19.7 x 42.9 | about 120 deg | none | 0.647 N.m | 0.59 | 0.95 | 0.43 |
| DS3218 | 20 kg.cm (rated, 23.5 at 6.8 V) | 60 g | about 40.5 x 20 x 40 | 180 or 270 deg | none | 1.177 N.m | 0.33 | 0.52 | 0.23 |
| STS3215 | 16.5 kg.cm | 55 g | 45.2 x 24.7 x 35 | 360 deg | 12-bit encoder, serial bus | 0.971 N.m | 0.39 | 0.63 | 0.28 |

At the weak case derate of 0.4 the MG996R shoulder pair rises to 0.89 and the single shoulder servo to 1.42, which is why the two-servo shoulder was chosen. With the DS3218 the pair is at 0.49 and a single servo at 0.78 even then.

**Why not change now.**
- *DS3218.* It is the best upgrade for the shoulder and elbow and a single DS3218 would pass F-03 at the shoulder, which would remove a servo and the load-sharing uncertainty (A-11). I could read it only from one seller page (sold out) that lists the stall current as absent and the outline only as a line of dimensions. Whether its mounting holes and flange match the MG996R pocket has not been checked and its limit is 6.8 V. Treat it as a swap to check when a supplier drawing is in hand, not as a design change.
- *STS3215.* It is the technically strongest choice for a research arm, because the encoder gives measured joint angles (which turns the simulation's servo model into something that can be identified), it has a 360 degree range and the SO-ARM100 and SO-ARM101 arms use it. It does not fit the current pockets (45.2 x 24.7 x 35 against 40.7 x 19.7 x 42.9), it needs a serial driver board and its torque pairing by voltage is inferred from a machine-translated datasheet. It would be a redesign of the base, turret and links, so it belongs to a second version.

## 3. What was not checked

- Prices and stock in Kampala for any option other than the Neriko listings.
- Stall current of the MG90S, SG90 and DS3218 (not in the pages read).
- Whether any datasheet's torque is for the exact voltage the build will use. All figures are the supplier's.

## 4. Sources

[TowerPro MG996R datasheet (Cornell ECE copy)](https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2020_Projects/May_15_Demo/Smart%20Lock/W_pp445_yl656/datasheet/MG996R_Tower-Pro.pdf), [DSSERVO DS3218 Pro seller page](https://rcdrone.top/products/dsservo-ds3218-pro-20kg-servo), [STS3215 datasheet, translated copy](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf).