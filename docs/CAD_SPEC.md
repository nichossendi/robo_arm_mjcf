# CAD_SPEC

Status: **CAD part 1 (base, turret, upper arm, forearm): reference model built and checked by script. Fusion 360 master not yet built.** Written 26/10/2026.

This document is the dimensioned specification that the Fusion 360 master is built from (`docs/FUSION_GUIDE.md` is the step-by-step). The reference model in `src/robo_arm_mjcf/cad_parts.py` (CadQuery) implements the same specification, so every number below can be checked by `scripts/build_cad.py` and `tests/test_cad_spec_doc.py` fails if a number here no longer matches the parameters. The reference model is not the project's CAD master and is not printed from.

**The servo outline is provisional.** The MG996R datasheet drawing could not be read as text. Only the body size 40.7 x 19.7 x 42.9 mm comes from a text source (the listing and the datasheet text). Eleven further values (section 3) are typical values for this servo family, marked `PROVISIONAL` in the code (boss_h, shaft_from_end, flange_bottom, flange_t, flange_len, hole_spacing_long, hole_pair_spacing, hole_d, horn_stack, horn_d, horn_screw_r). **No part may be sent to print until they are replaced by measurements of the real servo** (`cad/servo_measurements.csv`). Changing them re-derives the stack and the build script reports whether the design still closes.

All lengths are in millimetres, angles in degrees.

## 1. Design intent

| Choice | Value | Why |
|---|---|---|
| Kinematics | L1 = 140, L2 = 140, L3 = 120, z0 = 80 | Original design (`docs/DESIGN.md`). Only z0 - L3 = -40 affects reach and torque, so the original values z0 = 60, L3 = 100 and these give identical results (tested). z0 was raised because the stack-up needs at least 75.15 (section 4). |
| Yaw (J1) support | two 6806-2RS deep-groove bearings, 12 apart, in a housing on the base deck. The turret hangs from a spigot that runs in both | F-06: the arm's tipping moment at the worst pose is 0.438 N.m. A thrust bearing that is only sat on resists 0.107 N.m before one side unloads, so it would pass 0.331 N.m to the yaw servo spline. The bearing pair takes it as a radial couple (36 N per bearing) |
| Yaw servo | recessed in a through-opening of the base plate, case bottom 0.5 above the mounting face | Gives the 6.5 mm that the bearing pair needs, so z0 stays at 80 and the upper arm hub keeps 3.0 mm above the turret |
| J1 drive | horn screwed to the spigot floor. The yaw servo screws are tightened last | The servo then centres itself on the bearing axis within the clearance of its flange holes and carries torque only |
| Shoulder (J2) | two MG996R, one each side of the arm, horns clamping a central hub | Topology (load sharing, assumption A-11, nominal 0.8). The two servos are aligned the same way: horns screwed to the hub first, cheek screws tightened last, then the two servos trimmed against each other in software (`docs/DESIGN.md` section 9) |
| Elbow (J3) | one MG996R on the +y face of the upper arm end block, shaft towards -y; the forearm hub hangs on its horn | Single spline support is enough here: 1.76 N of distal weight ( mass model, payload included) acting within about 25 mm of the servo's output bearing gives at most about 0.04 N.m on the spline, a tenth of the 0.44 N.m at J1. The shoulder splines carry 1.4 N each |
| Upper arm end block | 6 mm wall above and below the elbow servo pocket, R4 fillets where the beam meets the hub and the block | The topology study (`docs/TOPOLOGY_STUDY.md`) found the highest fatigue stress of the arm in the 4 mm wall under the pocket (margin 1.25 against P-06), 6 mm and the fillets raise the margin to 2.0 and the stiffness by 62% for 1.6 g. Topology optimisation was assessed and not adopted |
| Horn screws | the servos' own self-tapping screws, driven from the horn side into 2.2 mm pilot holes in the printed part | Plastic horns have clearance holes, the screws need material to cut into |
| Print orientation | see `cad/PRINT_NOTES.md` | Upper arm and forearm are 176 and 170 long axis-aligned and print rotated 45 degrees about the vertical axis |

## 2. Frames

| Frame | Origin | Axes |
|---|---|---|
| base_link | on the J1 axis, in the underside (mounting face) of the base plate (M-02) | +x forward (towards the task areas), +y left, +z up |
| upper arm link | on the shoulder axis (J2) | +x along the link towards the elbow, +y as base_link at zero yaw, +z up at zero elevation |
| forearm link | on the elbow axis (J3) | +x along the link towards the wrist, +y and +z as above |
| servo frame | on the output shaft axis, at the case lid | +z along the shaft (out of the lid), long axis of the body along x, body extends 30.7 towards -x and 10.0 towards +x |

Joint angle convention (verified by a test against the IK): the absolute elevation of the upper arm is th2 and of the forearm is th2 + th3, measured from +x towards +z.

## 3. Servo outline in the servo frame (MG996R, provisional)

| Quantity | Value | Source |
|---|---|---|
| Body length, width, overall height | 40.7, 19.7, 42.9 | listing and datasheet text |
| Case height below the lid | 37.9 | derived: 42.9 - boss height 5.0 |
| Output spline boss height above the lid | 5.0 | provisional |
| Shaft to the nearer end of the body | 10.0 | provisional |
| Shaft to the far end of the body | 30.7 | derived from the body length |
| Flange: underside above the case bottom, thickness, overall length | 27.0, 2.5, 54.0 | provisional |
| Flange top below the lid | 8.4 | derived |
| Spline top above the flange top face | 13.4 | derived |
| Mounting holes: long spacing, pair spacing, diameter | 49.5, 10.0, 4.5 | provisional |
| Hole positions in the servo frame (x, y) | (-35.1, +-5.0) and (14.4, +-5.0) | derived (flange centred 10.35 behind the shaft) |
| Horn: stack above the spline end, disc diameter, screw circle radius | 3.0, 22.0, 9.0 | provisional |
| Clearance per side in every servo pocket (P-04) | 0.30 | to be calibrated with a test coupon |
| Pocket around the servo body | x from -31.0 to 10.3, half width 10.15 | body plus clearance |

## 4. J1 stack (base_link z, at yaw 0)

| Level | z | How it is fixed |
|---|---|---|
| Mounting face (base_link origin, M-01, M-02) | 0.00 | |
| Yaw servo case bottom | 0.50 | recessed in the base plate opening, clear of the mounting surface |
| Base plate top | 6.00 | plate thickness 6 |
| Deck underside = servo flange top | 30.00 | servo bottom + flange height 27.0 + flange 2.5 |
| Servo lid | 38.40 | servo bottom + case 37.9 |
| Deck top = lower bearing seat | 39.40 | 1.0 above the lid. Deck thickness is derived: 9.4 |
| Spline top | 43.40 | lid + boss 5.0 |
| Horn top = spigot floor underside | 46.40 | spline top + horn 3.0 |
| Lower bearing | 39.40 to 46.40 | outer ring on the deck top, a 0.5 deep relief (dia 36) under the inner ring |
| Spigot floor top | 50.40 | floor 4.0 thick, horn screwed to its underside |
| Housing ridge between the outer rings | 46.40 to 51.40 | 5.0, inner dia 36: touches the outer rings only |
| Upper bearing | 51.40 to 58.40 | carries the turret weight on its inner ring |
| Housing top | 58.40 | |
| Spigot shoulder (dia 34) | 58.40 to 59.00 | bears on the upper inner ring only |
| Turret underside | 59.00 | 0.6 above the housing top |
| Turret top | 63.00 | plate 4.0 |
| Upper arm hub bottom | 66.00 | z0 - 14: 3.0 above the turret top (minimum 2) |
| Shoulder servo underside + clearance | 69.85 | z0 - 9.85 - 0.3: 6.85 above the turret top (minimum 2) |
| Shoulder axis z0 | 80.00 | minimum 75.15 = turret top 63.00 + 2.0 gap + servo half-width 9.85 + clearance 0.30; margin 4.85 |

Bearing centre-to-centre spacing: 12.0. The spigot bottom end (39.40) is 1.0 above the servo lid. The spigot bore (24) clears the horn disc (22) and the output boss (14). If the measured horn is larger than 22, the next size (6807, bore 35) is needed.

## 5. Parts

### 5.1 Base (print up-axis Z, 100 x 100 x 58.4)

| Feature | Dimensions |
|---|---|
| Base plate | 100 x 100 x 6, corners R6, origin at the underside centre |
| Mount holes (M-01) | 4 x dia 4.5 at (+-40, +-40) |
| Cable slot (M-04) | 5 x 20 through the plate, x from -47 to -42, y +-10 |
| Servo opening in the plate | x from -39.6 to 18.9, y +-10.15: the servo body plus 4.5 past each flange hole, so that the flange screws can be driven from below. The web to the cable slot is 2.4 |
| Posts | four 10 x 10 at (-39, +-28) and (26, +-28), from the plate top to the deck underside |
| Deck | 75 x 66 (x from -44 to 31, y +-33), z 30.0 to 39.4, corners R5 |
| Deck servo opening | through the deck, x from -31.0 to 10.3, y +-10.15 |
| Servo screw holes | 4 blind pilot holes dia 3.3 from below at the servo hole positions, stopping 2.0 below the deck top (P-02). M4 thread-forming screws through the servo flange |
| Bearing housing | dia 50 (wall 4), z 39.4 to 58.4, on the deck, bore dia 42 for each outer ring, ridge inner dia 36 from 46.4 to 51.4, relief dia 36, 0.5 deep, in the deck top under the lower inner ring. Where the housing passes over the deck servo opening (behind the shaft, abs(y) < 10.15) it bridges the gap |

### 5.2 Turret, one part (print up-axis Z, 86 x 72 x 62.6)

| Feature | Dimensions |
|---|---|
| Plate | 86 x 72 (x from -48 to 38, y +-36), z 59.0 to 63.0, corners R8 |
| Spigot | dia 30 (bearing bore, press fit to be calibrated), z 39.4 to 59.0, bore 24 |
| Spigot shoulder | dia 34, z 58.4 to 59.0 |
| Spigot floor | z 46.4 to 50.4 inside the spigot, four horn-screw pilot holes dia 2.2 from below on radius 9 at 45, 135, 225 and 315 degrees, 3.5 deep, centre hole dia 7 for the horn centre screw head |
| Access hole | dia 8 through the plate on the J1 axis, for driving the horn centre screw |
| Wire pass-through | dia 12 at (-40, 0) |
| Cheeks (two) | 72 x 4 at y = +-17.4 to +-21.4, x from -46 to 26, from the plate up to z = 102, top corner R12 |
| Shoulder servo openings (one per cheek) | 41.3 x 20.3 (x from -31.0 to 10.3, z from 69.85 to 90.15, centred on the axis at z = 80) through the cheek |
| Shoulder servo screw holes | 4 per cheek, dia 4.4 through, at the servo hole positions about the axis. M4 hex nut pockets (7.3 across flats, 1.8 deep) on the inner face, flats facing +-x |

Cheek gap (inner faces): 34.8 = 2 x 17.4, where 17.4 = hub half-thickness 5 + horn stack 3 + spline protrusion past the cheek 9.4 (13.4 - 4); derived in `cad_params.shoulder_y`. The spline top is then 8.0 from the arm plane, exactly the hub face plus the horn stack. Servo-to-servo width: 101.8.

### 5.3 Upper arm (link frame, print up-axis Y, 176 x 32.3 x 10, prints rotated 45 degrees about Y)

| Feature | Dimensions |
|---|---|
| Hub | dia 28, thickness 10 (y +-5), on the shoulder axis |
| Hub holes | four horn-screw pilot holes dia 2.2 through, on radius 9 at 45 degrees (screws from each horn side), centre hole dia 3.4 |
| Beam | x from 10 to 100, 16 high (z +-8), 10 thick |
| Elbow block | x from 96 to 162 (L1 - 44 to L1 + 22), z +-16.15 (pocket half height 10.15 + wall 6), 10 thick, outer corners R4.15 (so that the face at x = 96 is straight to z = +-12 for the junction fillet) |
| Junction fillets | R4 at the four concave corners where the beam meets the hub (z = +-8) and the block face at x = 96 (z = +-8), drawn in the profile sketch, so the part stays a single extrusion |
| Elbow servo opening | through the block, x from L1 - 31 to L1 + 10.3, z +-10.15, sharp corners (corner reliefs were tried and raised the stress) |
| Elbow servo screw holes | four dia 4.4 through, with M4 nut pockets (7.3 across flats, 3.2 deep) on the -y face |

### 5.4 Forearm (link frame, print up-axis Y, 170 x 28.0 x 26.4, prints rotated 45 degrees about Y)

| Feature | Dimensions |
|---|---|
| Hub | dia 28, y from -21.4 to -11.4 (10 thick, centred at -16.4, outboard on the horn side of the elbow servo), on the elbow axis, pilots dia 2.2 on radius 9, centre hole dia 3.4 |
| Beam | 10 thick, 16 high, starting at x = 10, running at y = -16.4, jogging back to y = 0 over x = 25 to 65 and continuing at y = 0 to x = L2 + 10 |
| Wrist block (placeholder) | x from 116 to 156 (L2 - 24 to L2 + 16), z +-14, 10 thick, corners R6 |
| Wrist interface (placeholder) | pivot bore dia 8 at x = L2, four M3 holes (dia 3.4) on an 18 x 18 square |

## 6. Assembly sequence (the order matters for alignment)

1. Press the two bearings into the base housing (lower one first, onto the deck, upper one onto the ridge).
2. Screw the yaw servo's round horn to the underside of the spigot floor with its own self-tapping screws.
3. Fit the yaw servo into the base from below, through the plate opening, with its four M4 screws started but loose. Lower the turret spigot through both bearings until the horn meets the spline. Press the horn on and drive the horn centre screw through the access hole.
4. Tighten the yaw servo screws from below. The servo has centred itself on the bearing axis within the clearance of its flange holes, so the spline is not side-loaded.
5. Shoulder: screw both horns to the upper arm hub, fit the shoulder servos onto them from outside the cheeks, then tighten the cheek screws. Trim the two servos against each other in software before loading the arm (`docs/DESIGN.md` section 9).
6. Elbow: fit the elbow servo into the upper arm block, then the forearm hub onto its horn.

## 7. Verification performed by script

`scripts/build_cad.py` regenerates `reports/cad_build.md`. The most recent result:

- All four parts are single valid solids (volumes 112,017 / 44,936 / 31,024 / 32,389 mm3).
- All dimensional checks pass (section 4 stack, P-02 thicknesses, M-01, the hub and servo clearances above the turret, the horn inside the spigot).
- No interference (largest overlap 0.00 mm3) between any pair of bodies, fixed pairs included (base, yaw servo, two bearing envelopes), over the five extreme poses of the design study (two of them also at yaw -55 and +55 degrees) and over 20 task poses (centre and four corners of both task areas at both grasp heights, each at the yaw it needs). Positive controls confirm that the checker reports an overlap when a servo is moved into the turret, when a bearing is seated too low and when the spigot is made 1 mm too large.
- The upper arm (176) and the forearm (170) fit a 170 square footprint when rotated 45 degrees about the print axis (138.3 and 131.7).
- Masses: solid upper bounds base 138.9 g, turret 55.7 g, upper arm 38.5 g, forearm 40.2 g. A shell model (1.2 mm skin, 25% infill, both assumptions) gives 82.4 / 44.0 / 23.8 / 22.9 g.
- Fatigue (P-06) and stiffness of the plates are assessed by `scripts/topology_study.py` (`docs/TOPOLOGY_STUDY.md`). Against the 48.8 g per link assumed in the torque analysis, the assumption is conservative for these two links. The wrist, gripper and servos are not in these models.

What the script does not establish: whether the real servo fits (the outline is provisional), whether the bearings can be obtained, whether the print service can hold the press fits and the 0.3 clearance and stress or deflection of any part (not analysed).

## 8. Alternatives considered

| Alternative | Why it was not chosen |
|---|---|
| Turret on a 51108 thrust bearing (40 x 60 x 13), located by a ring in its bore, horn screwed to the turret | A thrust bearing only resists tipping while every ball stays loaded: at most W x r = 4.3 N x 25 mm = 0.107 N.m, against 0.438 N.m from the arm. The remaining 0.331 N.m would go through the horn into the yaw servo, which F-06 forbids |
| Turret carried directly on the yaw servo horn | Same objection, with no bearing at all |
| Bearing pair with the yaw servo standing on the plate | Turret top 69.5: the upper arm hub would hit the turret at z0 = 80, keeping 2 mm under the hub needs z0 of at least 85.5, with L3 raised by the same amount |
| A torque-only coupling (slots and pins, Oldham type) between horn and turret | Not needed once the servo self-aligns on assembly, two collinear slots would not absorb offset in every direction and a true Oldham coupling adds a part and backlash |
| A lazy-susan turntable bearing | Moment rating and dimensions vary by vendor and none was in hand to measure |
| Continuous locating ring or tabs on the deck, nuts in the deck | Superseded by the housing, the deck holds thread-forming screws directly at 9.4 mm |
| Keep z0 = 60 | Not possible with the bearings and the 42.9 mm servo (minimum z0 = 75.15). raising z0 and L3 together leaves the kinematics unchanged |

| Topology optimisation (SIMP) of the links and cheeks | Assessed in `docs/TOPOLOGY_STUDY.md` and not adopted: the parts are sized by servo mounting and printability, not by stress or stiffness. The gains are a few grams (shoulder utilisation changes by less than 0.01) against 70 to 135% more printed edge length, 5 to 12 more holes and members below the 2 mm wall rule |

Not studied: mounting the shoulder servos inside the cheeks, a belt or gear reduction at J1.

## 9. Open items and risks

1. **Provisional servo dimensions** (eleven values, section 3). Read them from page 2 of the datasheet (the outline drawing) or measure the part, enter them in `cad/servo_measurements.csv` and rerun `python scripts/build_cad.py --servo-csv cad/servo_measurements.csv`. If z0 must exceed 80, L3 is raised by the same amount, which leaves the results unchanged (tested), but L3 is then fixed by the gripper design later on.
2. **Bearings 6806-2RS (two)**: standard ISO dimensions (30 x 42 x 7), 61806 has the same boundary dimensions. Availability in Kampala or online has not been checked. The ridge (36) and shoulder (34) diameters are approximate abutment diameters. Check them against the catalogue of the bearing bought.
3. **Press fits** of the outer rings in the housing and of the spigot in the inner rings depend on the printer. The first order includes a fit coupon (`cad/PRINT_NOTES.md`).
4. **Clearance** of 0.3 per side is a guess for an unknown printer.
5. **Strength** is not analysed. The first print is a fit test, deflection of the 16 x 10 beam is a later question.
6. **Wrist interface** is a placeholder. The wrist, the gripper and the mount interface checks, including the fingertip clearance above the table at the 15 mm grasp height are designed later on.