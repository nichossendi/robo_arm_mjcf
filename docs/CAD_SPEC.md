# CAD_SPEC

Status: **CAD parts 1 and 2 (base, turret, upper arm, forearm, wrist bracket, gripper body, two fingers, pinion): reference model built and checked by script. Fusion 360 master not yet built.** Part 1 written 26/10/2026, part 2 added 29/10/2026.

This document is the dimensioned specification that the Fusion 360 master is built from (`docs/FUSION_GUIDE.md` is the step-by-step). The reference models in `src/robo_arm_mjcf/cad_parts.py` and `src/robo_arm_mjcf/cad_tool.py` (CadQuery) implement the same specification, so every number below can be checked by `scripts/build_cad.py` and `tests/test_cad_spec_doc.py` fails if a number here no longer matches the parameters. The reference model is not the project's CAD master and is not printed from.

**Both servo outlines are provisional.** The MG996R datasheet drawing could not be read as text. Only the body size 40.7 x 19.7 x 42.9 mm comes from a text source (the listing and the datasheet text). Eleven further values (section 3) are typical values for this servo family, marked `PROVISIONAL` in the code (boss_h, shaft_from_end, flange_bottom, flange_t, flange_len, hole_spacing_long, hole_pair_spacing, hole_d, horn_stack, horn_d, horn_screw_r). The micro servos (MG90S and SG90) have four text-sourced values and ten provisional ones (section 10). **No part may be sent to print until they are replaced by measurements of the real servos** (`cad/servo_measurements.csv`, `cad/micro_servo_measurements.csv`). Changing them re-derives the stacks and the build script reports whether the design still closes.

All lengths are in millimetres, angles in degrees.

## 1. Design intent

| Choice | Value | Why |
|---|---|---|
| Kinematics | L1 = 140, L2 = 140, L3 = 130, z0 = 90 | Default design (`docs/DESIGN.md`). Only z0 - L3 = -40 affects reach and torque, so the values z0 = 60, L3 = 100 and these give identical results (tested). z0 was raised to 80 on next design because the stack-up needs at least 75.15 (section 4) and to 90 on the subsequent design so that the roll servo clears the forearm wrist block at the extreme wrist angles (section 12) |
| Yaw (J1) support | two 6806-2RS deep-groove bearings, 12 apart, in a housing on the base deck. The turret hangs from a spigot that runs in both | F-06: the arm's tipping moment at the worst pose is 0.438 N.m. A thrust bearing that is only sat on resists 0.107 N.m before one side unloads, so it would pass 0.331 N.m to the yaw servo spline. The bearing pair takes it as a radial couple (36 N per bearing) |
| Yaw servo | recessed in a through-opening of the base plate, case bottom 0.5 above the mounting face | Gives the 6.5 mm that the bearing pair needs and keeps the turret low |
| J1 drive | horn screwed to the spigot floor, the yaw servo screws are tightened last | The servo then centres itself on the bearing axis within the clearance of its flange holes and carries torque only |
| Shoulder (J2) | two MG996R, one each side of the arm, horns clamping a central hub | Topology (load sharing, assumption A-11, nominal 0.8). The two servos are aligned the same way: horns screwed to the hub first, cheek screws tightened last, then the two servos trimmed against each other in software (`docs/DESIGN.md` section 9) |
| Elbow (J3) | one MG996R on the +y face of the upper arm end block, shaft towards -y. The forearm hub hangs on its horn | Single spline support is enough here: 1.76 N of distal weight (Mass model, payload included) acting within about 25 mm of the servo's output bearing gives at most about 0.04 N.m on the spline, a tenth of the 0.44 N.m at J1. The shoulder splines carry 1.4 N each |
| Upper arm end block | 6 mm wall above and below the elbow servo pocket, R4 fillets where the beam meets the hub and the block | The topology study (`docs/TOPOLOGY_STUDY.md`) found the highest fatigue stress of the arm in the 4 mm wall under the pocket (margin 1.25 against P-06); 6 mm and the fillets raise the margin to 2.0 and the stiffness by 62% for 1.6 g. Topology optimisation was assessed and not adopted |
| Wrist pitch (J4) | MG90S in a pocket through the forearm wrist block, flange on the +y face, shaft towards -y. The wrist bracket hangs on its horn | Same single-support layout as the elbow, at a tenth of the load (section 13) |
| Wrist roll (J5) | SG90 standing on the wrist bracket's roll plate, shaft on the tool axis | The roll axis is the tool axis, so the gripper turns about the TCP and roll changes no position |
| Gripper | parallel jaws: one MG90S on the tool axis turns a pinion that drives two racks in opposite directions, each rack carrying a finger | Parallel pads keep the grip centred on the TCP at any opening, and the gear ratio is fixed (no linkage singularities). A linkage gripper was considered (section 14) |
| Horn screws | the servos' own self-tapping screws, driven from the horn side into pilot holes in the printed part (2.2 for the MG996R, 1.6 for the micro servos) | Plastic horns have clearance holes. The screws need material to cut into |
| Print orientation | see `cad/PRINT_NOTES.md` | Upper arm and forearm are 176 and 170 long axis-aligned and print rotated 45 degrees about the vertical axis |

## 2. Frames

| Frame | Origin | Axes |
|---|---|---|
| base_link | on the J1 axis, in the underside (mounting face) of the base plate (M-02) | +x forward (towards the task areas), +y left, +z up |
| upper arm link | on the shoulder axis (J2) | +x along the link towards the elbow, +y as base_link at zero yaw, +z up at zero elevation |
| forearm link | on the elbow axis (J3) | +x along the link towards the wrist, +y and +z as above |
| tool frame | on the wrist pitch axis (J4), in the arm plane | +u along the tool axis towards the TCP, +y along the J4 axis (as above), +w = u x y. At the top-down pose +u points down and +w radially outward |
| servo frame | on the output shaft axis, at the case lid | +z along the shaft (out of the lid), long axis of the body along x, body extends towards -x by the far-end distance (30.7 for the MG996R, 17.0 for the micro servos) |

Joint angle convention (verified by a test against the IK): the absolute elevation of the upper arm is th2 and of the forearm is th2 + th3, measured from +x towards +z. The tool axis is at absolute angle phi = th2 + th3 + th4; the grasps use phi = -90 (pointing down). Roll (J5) is a rotation about +u.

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
| Lower bearing | 39.40 to 46.40 | outer ring on the deck top; a 0.5 deep relief (dia 36) under the inner ring |
| Spigot floor top | 50.40 | floor 4.0 thick, horn screwed to its underside |
| Housing ridge between the outer rings | 46.40 to 51.40 | 5.0, inner dia 36: touches the outer rings only |
| Upper bearing | 51.40 to 58.40 | carries the turret weight on its inner ring |
| Housing top | 58.40 | |
| Spigot shoulder (dia 34) | 58.40 to 59.00 | bears on the upper inner ring only |
| Turret underside | 59.00 | 0.6 above the housing top |
| Turret top | 63.00 | plate 4.0 |
| Upper arm hub bottom | 76.00 | z0 - 14: 13.0 above the turret top (minimum 2) |
| Shoulder servo underside + clearance | 79.85 | z0 - 9.85 - 0.3: 16.85 above the turret top (minimum 2) |
| Shoulder axis z0 | 90.00 | minimum 75.15 = turret top 63.00 + 2.0 gap + servo half-width 9.85 + clearance 0.30, margin 14.85 |

Bearing centre-to-centre spacing: 12.0. The spigot bottom end (39.40) is 1.0 above the servo lid. The spigot bore (24) clears the horn disc (22) and the output boss (14). If the measured horn is larger than 22, the next size (6807, bore 35) is needed.

## 5. Parts of CAD part 1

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

### 5.2 Turret, one part (print up-axis Z, 86 x 72 x 72.6)

| Feature | Dimensions |
|---|---|
| Plate | 86 x 72 (x from -48 to 38, y +-36), z 59.0 to 63.0, corners R8 |
| Spigot | dia 30 (bearing bore, press fit to be calibrated), z 39.4 to 59.0, bore 24 |
| Spigot shoulder | dia 34, z 58.4 to 59.0 |
| Spigot floor | z 46.4 to 50.4 inside the spigot, four horn-screw pilot holes dia 2.2 from below on radius 9 at 45, 135, 225 and 315 degrees, 3.5 deep, centre hole dia 7 for the horn centre screw head |
| Access hole | dia 8 through the plate on the J1 axis, for driving the horn centre screw |
| Wire pass-through | dia 12 at (-40, 0) |
| Cheeks (two) | 72 x 4 at y = +-17.4 to +-21.4, x from -46 to 26, from the plate up to z = 112, top corner R12 |
| Shoulder servo openings (one per cheek) | 41.3 x 20.3 (x from -31.0 to 10.3, z from 79.85 to 100.15, centred on the axis at z = 90) through the cheek |
| Shoulder servo screw holes | 4 per cheek, dia 4.4 through, at the servo hole positions about the axis, M4 hex nut pockets (7.3 across flats, 1.8 deep) on the inner face, flats facing +-x |

Cheek gap (inner faces): 34.8 = 2 x 17.4, where 17.4 = hub half-thickness 5 + horn stack 3 + spline protrusion past the cheek 9.4 (13.4 - 4), derived in `cad_params.shoulder_y`. The spline top is then 8.0 from the arm plane, exactly the hub face plus the horn stack. Servo-to-servo width: 101.8.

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
| Wrist block | x from 116 to 156 (L2 - 24 to L2 + 16), z +-14, 10 thick (y +-5), corners R6 |
| Wrist servo pocket (J4, MG90S) | through the block, x from L2 - 17.3 to L2 + 6.3 (122.7 to 146.3), z +-6.4: the micro servo body plus 0.3 per side, shaft on x = L2 |
| Wrist servo screw holes | two M2 pilots dia 1.6 through the block at x = L2 - 19.25 and L2 + 8.25 (120.75 and 148.25), z = 0, the flange seats on the +y face |

The wrist block keeps 6.7 and 9.7 of wall at the two ends of the pocket and 7.6 above and below it. The wrist servo carries 0.017 of its usable torque (`docs/DESIGN.md` section 10), so the block is not load-limited.

## 6. Assembly sequence (the order matters for alignment)

1. Press the two bearings into the base housing (lower one first, onto the deck, upper one onto the ridge).
2. Screw the yaw servo's round horn to the underside of the spigot floor with its own self-tapping screws.
3. Fit the yaw servo into the base from below, through the plate opening, with its four M4 screws started but loose. Lower the turret spigot through both bearings until the horn meets the spline, press the horn on and drive the horn centre screw through the access hole.
4. Tighten the yaw servo screws from below. The servo has centred itself on the bearing axis within the clearance of its flange holes, so the spline is not side-loaded.
5. Shoulder: screw both horns to the upper arm hub, fit the shoulder servos onto them from outside the cheeks, then tighten the cheek screws. Trim the two servos against each other in software before loading the arm (`docs/DESIGN.md` section 9).
6. Elbow: fit the elbow servo into the upper arm block, then the forearm hub onto its horn.
7. Wrist and gripper: section 15.

## 7. Verification of CAD part 1 performed by script

`scripts/build_cad.py` regenerates `reports/cad_build.md`. The most recent result:

- All four parts are single valid solids (volumes 112,017 / 50,696 / 31,024 / 30,193 mm3).
- All dimensional checks pass (section 4 stack, P-02 thicknesses, M-01, M-04, the hub and servo clearances above the turret, the horn inside the spigot).
- No interference (largest overlap 0.00 mm3) between any pair of bodies, fixed pairs included (base, yaw servo, two bearing envelopes), over the five extreme poses of the design study (two of them also at yaw -55 and +55 degrees) and over 20 task poses (centre and four corners of both task areas at both grasp heights, each at the yaw it needs). The same checks include the wrist servo and the whole tool (section 16). Positive controls confirm that the checker reports an overlap when a servo is moved into the turret, when a bearing is seated too low and when the spigot is made 1 mm too large.
- The upper arm (176) and the forearm (170) fit a 170 square footprint when rotated 45 degrees about the print axis (138.3 and 131.7).
- Masses: solid upper bounds base 138.9 g, turret 62.9 g, upper arm 38.5 g, forearm 37.4 g. A shell model (1.2 mm skin, 25% infill, both assumptions) gives 82.4 / 49.2 / 23.8 / 21.9 g.
- Fatigue (P-06) and stiffness of the plates are assessed by `scripts/topology_study.py` (`docs/TOPOLOGY_STUDY.md`). Against the 48.8 g per link assumed in the torque analysis, the assumption is conservative for these two links.

What the script does not establish: whether the real servos fit (the outlines are provisional), whether the bearings can be obtained, whether the print service can hold the press fits and the 0.3 clearance and the strength of any part beyond the plate study.

## 8. Alternatives considered for CAD part 1

| Alternative | Why it was not chosen |
|---|---|
| Turret on a 51108 thrust bearing (40 x 60 x 13), located by a ring in its bore, horn screwed to the turret | A thrust bearing only resists tipping while every ball stays loaded: at most W x r = 4.3 N x 25 mm = 0.107 N.m, against 0.438 N.m from the arm. The remaining 0.331 N.m would go through the horn into the yaw servo, which F-06 forbids |
| Turret carried directly on the yaw servo horn | Same objection, with no bearing at all |
| Bearing pair with the yaw servo standing on the plate | Turret top 69.5: before the raise, the upper arm hub would have hit the turret at z0 = 80. At z0 = 90 it would fit, but the recessed servo keeps the base 6.5 lower and leaves room for the wrist |
| A torque-only coupling (slots and pins, Oldham type) between horn and turret | Not needed once the servo self-aligns on assembly, two collinear slots would not absorb offset in every direction and a true Oldham coupling adds a part and backlash |
| A lazy-susan turntable bearing | Moment rating and dimensions vary by vendor and none was in hand to measure |
| Continuous locating ring or tabs on the deck, nuts in the deck | Superseded by the housing, the deck holds thread-forming screws directly at 9.4 mm |
| Keep z0 = 60 | Not possible with the bearings and the 42.9 mm servo (minimum z0 = 75.15), raising z0 and L3 together leaves the kinematics unchanged |
| Topology optimisation (SIMP) of the links and cheeks | Assessed in `docs/TOPOLOGY_STUDY.md` and not adopted: the parts are sized by servo mounting and printability, not by stress or stiffness. The gains are a few grams (shoulder utilisation changes by less than 0.01) against 70 to 135% more printed edge length, 5 to 12 more holes and members below the 2 mm wall rule |

Not studied: mounting the shoulder servos inside the cheeks, a belt or gear reduction at J1.

## 9. Open items and risks of CAD part 1

1. **Provisional servo dimensions** (eleven values, section 3). Read them from page 2 of the datasheet (the outline drawing) or measure the part, enter them in `cad/servo_measurements.csv` and rerun `python scripts/build_cad.py --servo-csv cad/servo_measurements.csv`. The z0 margin is now 14.85, so the measured MG996R would have to be much taller than assumed before z0 had to rise again.
2. **Bearings 6806-2RS (two)**: standard ISO dimensions (30 x 42 x 7), 61806 has the same boundary dimensions. Availability in Kampala or online has not been checked. The ridge (36) and shoulder (34) diameters are approximate abutment diameters; check them against the catalogue of the bearing bought.
3. **Press fits** of the outer rings in the housing and of the spigot in the inner rings depend on the printer. The first order includes a fit coupon (`cad/PRINT_NOTES.md`).
4. **Clearance** of 0.3 per side is a guess for an unknown printer.
5. **Strength** of the base and turret is not analysed. The first print is a fit test.

## 10. Micro servo outline in the servo frame (MG90S and SG90, provisional)

One outline serves the wrist pitch and gripper MG90S and the roll SG90. The SG90 listing gives 22.8 x 12.2 x 28.5; the ProtoSupplies SG90 listing gives a 23 x 12 x 26 mm body, 32 mm to the shaft top and 32 mm across the mounting ears and metal-gear versions are reported taller. The design uses the larger height (32).

| Quantity | Value | Source |
|---|---|---|
| Body length, width, overall height | 23.0, 12.2, 32.0 | listings (text) |
| Flange overall length | 32.0 | listing (text) |
| Case height below the lid | 26.0 | derived: 32.0 - boss height 6.0 |
| Output spline boss height above the lid | 6.0 | provisional |
| Shaft to the nearer end of the body | 6.0 | provisional |
| Shaft to the far end of the body | 17.0 | derived from the body length |
| Flange: underside above the case bottom, thickness | 16.0, 2.5 | provisional |
| Flange top below the lid | 7.5 | derived |
| Spline top above the flange top face | 13.5 | derived |
| Mounting holes: long spacing, one hole per end, diameter | 27.5, single, 2.0 | provisional |
| Hole positions in the servo frame (x) | -19.25 and 8.25 | derived (flange centred 5.5 behind the shaft) |
| Horn: stack above the spline end, arm span, screw radius | 2.0, 20.0, 6.0 | provisional |
| Envelope of the gear dome and spline | dia 12 | provisional |
| Screws | M2 self-tapping, as supplied with the servos, into pilots dia 1.6 | |

## 11. Tool frame stack (u, from the J4 axis along the tool axis)

| Level | u | How it is fixed |
|---|---|---|
| J4 axis (wrist bracket hub centre) | 0.0 | |
| Roll servo case end | 25.5 | roll lid - case height 26.0 |
| Roll plate, J4 side (roll servo flange seats on it) | 44.0 | parameter `roll_plate_u`, set by the clearance sweep of section 12 |
| Roll plate, far side | 47.0 | plate 3.0 |
| Roll servo lid | 51.5 | flange top + 7.5 |
| Roll horn top = gripper body top | 59.5 | lid + boss 6.0 + horn 2.0 |
| Top plate underside | 63.5 | plate 4.0 |
| Gripper servo case end | 64.5 | 1.0 below the top plate |
| Gripper servo flange top = ledge | 83.0 to 86.0 | ledge 3.0 under the flange |
| Gripper servo lid | 90.5 | case end + 26.0 |
| Gripper spline top | 96.5 | lid + boss 6.0 |
| Guide block top | 97.2 | top wall 2.5 above the channels; 0.7 above the spline top, so the servo can slide in under it |
| Pinion hub | 98.5 to 100.0 | on the horn (stack 2.0); parameter `pinion_spacer` 1.5 |
| Pinion gear | 100.0 to 106.0 | face 6.0, centre 103.0 |
| Rack channels | 99.7 to 106.3 | rack face 6.0 + 0.3 per side |
| Guide block bottom | 108.8 | floor 2.5 below the channels |
| Pads | 120.0 to 140.0 | pad height 20, centred on the TCP |
| TCP | 130.0 | = L3 |
| Object top at the grasp | 115.0 | grasp height 15 (object centre), 30 cube |
| Table at the grasp | 145.0 | |

At the top-down grasp the fingertips are 5.0 above the table (F-07 asks for 3) and the guide block bottom is 6.2 above the object top (minimum 5).

The J4 joint in y: the wrist servo flange sits on the wrist block's +y face (y = 5), its lid at y = -2.5 and its spline top at y = -8.5. The horn stack takes the bracket hub to y from -10.5 to -14.5.

## 12. Why the roll plate is at u = 44 and z0 rose to 90

On the roll plate was planned 10 closer to J4. The sweep of the wrist over its whole range at the task poses showed the roll servo case entering the forearm wrist block (188 and 354 mm3 at the two extreme poses): at the extreme wrist angles the tool axis folds back towards the forearm and the 26 mm case sits beside the block. Moving the roll servo 10 further out along the tool axis clears it, with a closest approach of 6.1 mm over the sweep (th4 from -108.9 to -52.8 degrees at the task poses). That made the tool 10 longer, so L3 became 130 and z0 rose by the same 10 to keep z0 - L3 = -40 and the kinematics. A regression test (`test_roll_servo_mounted_as_on_day_3_would_hit_the_forearm`) puts the plate back and confirms the collision.

## 13. Parts of CAD part 2

### 13.1 Wrist bracket (tool frame, print up-axis Y, 58 x 34.5 x 23.9, side plate on the bed)

| Feature | Dimensions |
|---|---|
| Hub | radius 11 about the J4 axis, y from -14.5 to -10.5 (4 thick) |
| Side plate | u from 0 to 47, w +-10, same y as the hub |
| Roll plate | u from 44 to 47, y from -14.5 to 9.4, w from -22.75 to 11.75 |
| Roll servo opening | through the roll plate, y +-6.4, w from -17.3 to 6.3 (the micro servo body plus 0.3, body towards -w) |
| Roll servo screw holes | two M2 pilots dia 1.6 at w = -19.25 and 8.25 |
| Horn interface | centre hole dia 2.6 and two pilots dia 1.6 at w = +-6 through the hub, for the horn arm of the wrist servo (screws from the horn side) |

### 13.2 Gripper body (tool frame, print up-axis X, 50 x 42.6 x 49.3, guide block bottom on the bed)

| Feature | Dimensions |
|---|---|
| Top plate | u from 59.5 to 63.5, y from -24.8 to 13.8, w +-9.4; screwed to the roll horn |
| Roll horn interface | centre hole dia 6 (the horn centre screw head sits in it), two M2 pilots dia 1.6 at y = +-6, for the horn screws driven from the horn side |
| Servo bay end walls | two, 3 thick, at y from -24.8 to -21.8 and from 10.8 to 13.8, w +-9.4, u from 63.5 to 97.2. The bay between them is open on both w sides |
| Ledge | u from 83 to 86, y from -21.8 to 10.8, w +-9.4, with a slot for the gripper servo body (y from -17.3 to 6.3, w from -6.4 to the +w edge, open towards +w) and two M2 pilots dia 1.6 at y = -19.25 and 8.25 |
| Guide block | u from 97.2 to 108.8, y +-25, w +-21.3 |
| Rack channels (two) | u from 99.7 to 106.3, w from +-8.2 to +-18.8, open at both ends of the block |
| Floor slots for the finger webs | u from 106.3 to 108.8, w from +-10.7 to +-16.3, open at both ends |
| Open centre | through the block between the channels, w +-5.7, y +-22.5 (lightening) |
| Pinion cavity | dia 21 about the tool axis, through the whole block |

Every wall and rack lip of the guide block is 2.5 (P-02 asks for 2.0). The channels run open-ended so that a rack can pass out of the block at full travel: each rack stays guided over 42.0 when closed and 32.7 when open (minimum 30). Where the pinion cavity crosses the inner floor lips (within 6.6 of the axis) the racks are held by the outer lips and the pinion.

*Assembly path.* The gripper servo slides into the bay along -w, its lid end passing through the ledge slot, until the lid meets the closed end of the slot. Its flange then lies under the ledge and is screwed to it. The guide block top wall is 0.7 above the spline top, which is why the pinion stands on a 1.5 hub: without it the wall would be 0.8 below the spline top and the servo could not go in. The pinion, already screwed to the horn, passes through the 21 mm cavity (pinion tip dia 19, horn span 20) onto the spline. Both paths are checked by the build script and by tests, with a positive control that removes the hub.

### 13.3 Finger, two identical parts (tool frame, print up-axis Y, 40 x 25.5 x 42, outer face on the bed)

| Feature | Dimensions (finger A; finger B is finger A turned 180 degrees about +u) |
|---|---|
| Rack bar | u from 100 to 106 (face 6), y from -24 to 18 (42 long), w from 8.5 (the pitch line) to 18.5 |
| Web | through the floor slot, u from 106 to 108.8, y from 2 to 18, w from 11 to 16 (5 thick) |
| Blade | u from 108.8 to 120, y from 10 to 18 (8 thick), w from -7 to 16 |
| Pad | u from 120 to 140, y from 10 to 18, w +-7; the inner face (y = 10 when closed) grips |

The reference model starts the rack at the pitch line and has no teeth, so the pinion and rack touch without overlap. The Fusion master adds the teeth: module 1, 20 degree pressure angle, 17 teeth on the pinion.

### 13.4 Pinion (print up-axis X, dia 19 x 7.5, hub up)

| Feature | Dimensions |
|---|---|
| Gear | module 1, 17 teeth, pitch dia 17, tip dia 19, face 6, u from 100 to 106 |
| Hub | dia 16, 1.5 thick, u from 98.5 to 100, on the horn side |
| Horn interface | centre hole dia 2.6 for a longer M2 centre screw (head on the gear face), two M2 pilots dia 1.6 at +-6 through hub and gear (the horn arm) |

### 13.5 Gripper sizing

| Quantity | Value | How |
|---|---|---|
| Pinion pitch radius | 8.5 | module 1 x 17 teeth / 2 |
| Usable pinion rotation | 110 degrees | assumed 120 degree travel minus 10 (as F-05) |
| Rack travel each | 16.3 | 8.5 x 110 degrees in radians |
| Pad gap | 20 closed to 52.6 open | F-04: at least 50 open, closed below the 30 object |
| Grip force per finger | 4.57 N | MG90S 0.216 N.m at 6 V x derate 0.6 x efficiency 0.6 / pitch radius |
| Grip force needed | 0.79 N | O1 (20 g) held by friction 0.3 on two pads at 2 m/s2 above gravity, safety factor 2, margin 5.8 |
| Finger load for fatigue | 7.6 N per pad | stall force with efficiency 1 |
| Static stall load | 12.7 N | |

The finger blade was sized for P-06 with the same 2D finite-element model and criteria as the plates (`docs/TOPOLOGY_STUDY.md`, section on CAD part 2): at 8 the fatigue margin is 2.5. At 6 it falls to 1.34 and fails. The beam estimate in `tool_params.tool_checks` gives 2.95 and is kept as a quick check.

## 14. Alternatives considered for CAD part 2

| Alternative | Why it was not chosen |
|---|---|
| Linkage (four-bar) parallel gripper | Fewer sliding surfaces, but the force and opening vary with the angle, it has more pivots (each a pin and its slop) and the pads move on an arc, so the TCP shifts along u with the opening. The rack and pinion keeps the TCP fixed and the ratio constant |
| Single moving jaw against a fixed jaw | Simpler, but the object is pushed sideways on closing and the grasp is not centred on the TCP |
| Gripper body in two parts (frame and a screwed-on rack guide), servo dropped in along the tool axis | Adds a part, four screws and a joint in the rack guide's load path, sliding the servo in sideways under a 1.5 pinion hub keeps one part |
| Roll servo lying across the tool axis, driving through gears | Shorter tool, but adds a gear pair and backlash on J5. The 10 mm saved was not needed once z0 and L3 rose together |
| Keep L3 = 120 and z0 = 80, move the roll servo body to the other side | The case would then clear the forearm at one end of the wrist range and hit it at the other. The sweep showed no orientation that clears both |
| Topology optimisation of the finger, bracket and gripper body | Assessed and not adopted (`docs/TOPOLOGY_STUDY.md`): the bracket and body are lightly loaded and in-plane holes in the finger would run horizontal in its print orientation |

## 15. Assembly of the wrist and gripper

1. Fit the wrist servo (MG90S) into the forearm wrist block from the +y side, flange on the face and drive its two M2 screws.
2. Centre the wrist servo (command 90 degrees). Screw its single-arm horn to the wrist bracket hub from the horn side, arm along w, then press the horn onto the spline with the tool axis along the forearm and drive a longer M2 centre screw through the hub.
3. Fit the roll servo (SG90) into the roll plate from the J4 side, body towards -w and drive its two M2 screws.
4. Centre the roll servo. Screw its single-arm horn to the gripper body top plate from the horn side, arm along y, press the horn onto the roll spline with the fingers' direction along y and drive the centre screw through the 6 mm hole from inside the empty bay.
5. Slide the gripper servo (MG90S) into the bay along -w until its lid stops at the end of the ledge slot and drive its two M2 screws through the flange into the ledge.
6. Screw the pinion (hub first) to the gripper servo's single-arm horn from the horn side. Command the gripper servo to its closed end, pass the pinion and horn up through the cavity and press the horn onto the spline, drive a longer M2 centre screw through the pinion.
7. Slide the two racks into their channels from opposite ends until the pads meet at the closed gap (20, use a 20 mm gauge block between them), then check the opening (52.6) by commanding the servo across its usable range.

## 16. Verification of CAD part 2 performed by script

`scripts/build_cad.py` regenerates `reports/cad_build.md` with parts 1 and 2 together. The most recent result:

- All four part 2 parts are single valid solids (volumes 5,823 / 16,490 / 7,045 / 1,593 mm3 for the wrist bracket, gripper body, finger and pinion) and fit the 170 part box.
- All tool checks pass: F-04 (opening and closed gap), grip force margin 5.8, F-07 (fingertips 5.00 above the table, body 6.20 above the object), TCP at L3, racks engaged and guided over the whole travel, walls at least 2.5, both assembly paths clear (spline 0.70 below the guide block, pinion cavity 0.5 larger than the horn), roll range 110 against 90 needed, finger fatigue margin.
- No interference between any pair of bodies, the tool included, at the extreme and task poses, and none inside the tool at the ends of roll and opening. Over the wrist range at the task poses the closest approach of the tool to the forearm and wrist servo is 6.1. Positive controls: a pinion 1 mm too large overlaps the rack, the roll plate position collides with the forearm and without the pinion hub the gripper servo cannot slide in.
- At the grasp poses the lowest point of the arm is the fingertip, 5.0 above the table.
- Masses (shell model): wrist bracket 6.6 g, gripper body 20.4 g, finger 6.0 g each, pinion 1.6 g. The torque consequences are in `docs/DESIGN.md` section 10.

## 17. Open items and risks of CAD part 2

1. **Provisional micro servo dimensions** (ten values, section 10). Measure one MG90S and one SG90, enter them in `cad/micro_servo_measurements.csv`, and rerun `python scripts/build_cad.py --micro-csv cad/micro_servo_measurements.csv`. The 28.5 height of the SG90 listing against 32 used here changes the tool stack by 3.5. The build script reports whether the clearances still hold.
2. **Horn shape.** The interfaces assume the single-arm horn with screw holes at 6 from the axis. The horns in the bag set the hole positions.
3. **Gear printing.** A module 1 gear is at the limit of FDM detail, ask the print service for a 0.2 mm layer and a 0.4 mm nozzle at most or buy a metal m1 17-tooth pinion and bore it to the spline adapter.
4. **Rack friction** in printed channels is unknown, the 0.6 efficiency is an assumption. The first print of the gripper body and fingers is a function test.
5. **Wiring** of the three micro servos along the forearm is not routed in the model.