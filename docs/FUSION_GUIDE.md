# FUSION_GUIDE

Status: **draft for CAD part 1** (base, turret, upper arm, forearm). Written 206/10/2026. Read with `docs/CAD_SPEC.md`, which holds every dimension and the reasons for them. This guide gives the order of work and the checks. The servo outline is provisional: build the servo as a separate body from the measured values as soon as you have them and do not print before that.

## 0. Setup

1. New design, units **mm**, **Z up** (Preferences, Default orientation: Z up). Name it `robo_arm_mjcf_cad1`.
2. Create these **user parameters** (Modify, Change parameters). The derived rows are the values the reference model computes from the others. Enter them as numbers first, then replace them by formulas once the sketches work. Rows marked PROVISIONAL are the servo values you must replace by measurements.

| Parameter | Value | Meaning |
|---|---|---|
| `L1` | 140 mm | shoulder axis to elbow axis |
| `L2` | 140 mm | elbow axis to wrist axis |
| `L3` | 120 mm | wrist axis to tool centre point |
| `z0` | 80 mm | shoulder axis height above base_link |
| `clr` | 0.3 mm | servo pocket clearance per side (P-04) |
| `base_t` | 6 mm | base plate thickness |
| `base_w` | 100 mm | base plate side |
| `deck_t` | 9.4 mm | derived: deck thickness (servo lid below the bearing seat) |
| `yaw_servo_bottom` | 0.5 mm | yaw servo case bottom above the mounting face (recessed in the plate) |
| `turret_t` | 4 mm | turret plate thickness |
| `cheek_t` | 4 mm | turret cheek thickness |
| `hub_t` | 10 mm | upper arm thickness |
| `hub_d` | 28 mm | hub diameter |
| `block_wall` | 6 mm | wall above and below the elbow servo pocket (topology study) |
| `junction_fillet` | 4 mm | fillet where the upper arm beam meets its hub and end block |
| `beam_h` | 16 mm | beam height in the arm plane |
| `servo_l` | 40.7 mm | MG996R body length (listing and datasheet) |
| `servo_w` | 19.7 mm | MG996R body width (listing and datasheet) |
| `servo_h` | 42.9 mm | MG996R overall height incl. boss (listing and datasheet) |
| `servo_boss_h` | 5 mm | PROVISIONAL, measure |
| `servo_shaft_from_end` | 10 mm | PROVISIONAL, measure |
| `servo_flange_bottom` | 27 mm | PROVISIONAL, measure |
| `servo_flange_t` | 2.5 mm | PROVISIONAL, measure |
| `servo_hole_dx` | 49.5 mm | PROVISIONAL, measure |
| `servo_hole_dy` | 10 mm | PROVISIONAL, measure |
| `horn_stack` | 3 mm | PROVISIONAL, measure |
| `bearing_d` | 30 mm | bearing bore (6806-2RS, two of them) |
| `bearing_D` | 42 mm | bearing outside diameter |
| `bearing_h` | 7 mm | bearing width |
| `bearing_spacer` | 5 mm | housing ridge between the two outer rings |
| `housing_wall` | 4 mm | bearing housing wall |
| `spigot_id` | 24 mm | turret spigot bore (clears the horn) |
| `spigot_floor_t` | 4 mm | spigot floor, horn screwed to its underside |
| `cheek_gap` | 34.8 mm | derived: distance between turret cheek inner faces |
| `deck_bottom` | 30.0 mm | derived: deck underside = yaw servo flange top |
| `deck_top` | 39.4 mm | derived: deck top = lower bearing seat |
| `horn_top` | 46.4 mm | derived: horn top = spigot floor underside |
| `turret_bottom` | 59.0 mm | derived: turret plate underside |
| `forearm_hub_y` | -16.4 mm | derived: forearm hub centre in y |

3. Make four components in the root: `base`, `turret`, `upper_arm`, `forearm`, plus a component `purchased` holding the servo and bearing envelopes. Use **joints** only for the assembly (section 6), not to place parts.
4. Origin: base and turret are modelled directly in base_link (origin on the J1 axis, in the underside of the base plate; +x forward, +y left, +z up). The links are modelled in their own link frames (origin on the proximal joint axis, +x along the link) and placed by joints.

## 1. Purchased envelopes first (component `purchased`)

1. **MG996R**: body 40.7 x 19.7 x 37.9, flange 54 x 19.7 x 2.5 with its underside 27 above the case bottom, output boss dia 14 x 5.0 on the lid, horn disc dia 22 x 3.0 on the boss. Shaft axis 10.0 from the near end of the body (30.7 from the far end). Save as one body, copy as needed.
2. **Bearing 6806-2RS** (two): ring bore 30, OD 42, width 7.
3. Check each envelope against the real part with calipers before you build on it.

## 2. Base

1. Sketch on the XY plane: 100 x 100 square centred on the origin, R6 corners. Extrude 6 upward (`base_t`). Four dia 4.5 holes at (+-40, +-40). Cable slot 5 x 20 at x = -47 to -42, y +-10.
2. Servo opening through the plate: x -39.6 to 18.9, y +-10.15. It is longer than the servo so that the four flange screws can be driven from below.
3. Four posts 10 x 10 at (-39, +-28) and (26, +-28), from z = 5.5 to 30.5 (0.5 overlap with the plate and the deck so that the union is one solid).
4. Deck: rectangle x -44 to 31, y +-33, R5 corners, z 30.0 to 39.4 (`deck_bottom` to `deck_top`).
5. Place the yaw servo envelope with its shaft on the origin, lid at z = 38.4, body towards -x. Cut the deck servo opening: x -31.0 to 10.3, y +-10.15.
6. Four blind pilot holes dia 3.3 from below at (-35.1, +-5.0) and (14.4, +-5.0), stopping 2.0 below the deck top (7.4 deep).
7. Bearing housing: cylinder dia 50 from the deck top (39.4) to 58.4. Bore dia 42 from 39.4 to 46.4 (lower bearing) and from 51.4 to 58.4 (upper bearing), between them a ridge with bore dia 36. Cut a relief dia 36, 0.5 deep, into the deck top under the lower bearing so that its inner ring runs free.
8. **Check**: bounding box 100 x 100 x 58.4, volume about 112,000 mm3.

## 3. Turret (one part)

1. Plate: x -48 to 38, y +-36, R8 corners, z 59.0 to 63.0.
2. Spigot: cylinder dia 30 from z = 39.4 up to the plate, bore dia 24. Shoulder dia 34 from 58.4 to 59.0 (it bears on the upper inner ring only).
3. Spigot floor: a solid disc inside the bore from 46.4 to 50.4. Four horn-screw pilot holes dia 2.2 from below on radius 9 at 45, 135, 225 and 315 degrees, 3.5 deep, centre hole dia 7.
4. Access hole dia 8 through the plate on the J1 axis, wire pass-through dia 12 at (-40, 0).
5. Two cheeks, 4 thick, at y = 17.4 to 21.4 and -21.4 to -17.4, x -46 to 26, from the plate up to z = 102, R12 on the top outer corner.
6. In each cheek: servo opening x -31.0 to 10.3, z 69.85 to 90.15 (centred on z0 = 80), four dia 4.4 holes at the servo hole positions about the axis ((-35.1, +-5.0), (14.4, +-5.0) in x and z), M4 hex nut pockets, 7.3 across flats, 1.8 deep, on the inner face, flats facing +-x.
7. **Check**: volume about 44,900 mm3, bounding box x -48 to 38, y +-36, z 39.4 to 102.

## 4. Upper arm (link frame)

1. Sketch on the XZ plane at y = 0 (shoulder axis at the origin, +x along the link). Hub dia 28 extruded +-5 in y. Beam x 10 to 100, z +-8. Elbow block x 96 to 162, z +-16.15 (servo pocket half height 10.15 + `block_wall` 6), outer corners R4.15 (the straight face must reach z = +-12 for the junction fillet).
2. Junction fillets R4 (`junction_fillet`) in the sketch, at the four concave corners where the beam meets the hub (top and bottom) and the block face at x = 96 (top and bottom). Keep them in the sketch rather than as 3D fillets, so that the part stays one extrusion.
3. Hub: four dia 2.2 pilot holes through on radius 9 at 45 degrees, centre hole dia 3.4.
4. Elbow servo opening x 109 to 150.3, z +-10.15 (L1 - 31 to L1 + 10.3), sharp corners (corner reliefs were tried and raised the stress). Four dia 4.4 holes at (L1 - 35.1, +-5.0) and (L1 + 14.4, +-5.0) in x and z, with M4 nut pockets (7.3 across flats, 3.2 deep) on the -y face.
5. **Check**: bounding box x -14 to 162, y +-5, z +-16.15; volume about 31,000 mm3.

## 5. Forearm (link frame)

1. Hub dia 28, y from -21.4 to -11.4, on the elbow axis (origin). Four dia 2.2 pilot holes on radius 9, centre dia 3.4.
2. Beam in the XY plane: 10 thick, z +-8. Path: starts at x = 10 at y = -16.4, runs to x = 25, jogs linearly to y = 0 at x = 65, continues to x = L2 + 10 = 150.
3. Wrist block (placeholder): x 116 to 156, z +-14, y +-5, R6, pivot bore dia 8 at x = L2, four dia 3.4 holes on an 18 x 18 square about it.
4. **Check**: bounding box x -14 to 156, y -21.4 to 5, z +-14, volume about 32,400 mm3.

## 6. Assembly and joints

Give the assembly these revolute joints and check that the axis directions match the convention in `docs/CAD_SPEC.md` section 2:

| Joint | Axis (base_link at zero yaw) | Origin | Range used |
|---|---|---|---|
| J1 yaw | +z | (0, 0, 0) on the J1 axis | about +-55 degrees by the task, servo 120 degrees |
| J2 shoulder | +y | (0, 0, 80) | elevation measured from +x towards +z |
| J3 elbow | +y | (L1, 0, 0) in the upper arm frame | relative angle, absolute forearm elevation is th2 + th3 |

Run Fusion's interference check at the poses listed in `reports/cad_build.md` (five extreme poses and 20 task poses). None should report an interference. Follow the assembly sequence in `docs/CAD_SPEC.md` section 6 when the parts are real: the yaw servo screws and the shoulder cheek screws are tightened last.

## 7. Export and compare

1. Export each of the four parts as STEP in the frame described in `docs/CAD_SPEC.md` section 2 (base and turret in base_link, the links in their link frames) to one folder, named `base.step`, `turret.step`, `upper_arm.step`, `forearm.step`.
2. Run `python scripts/build_cad.py --compare PATH_TO_FOLDER`. It compares the volume (within 15%) and the bounding box (within 2 mm per face) of each part with the reference model. It catches a wrong dimension or a wrong frame, not every detail. A part that fails is fixed in Fusion (or the reference is corrected, with the reason recorded in `docs/CAD_SPEC.md`).
3. Export STL for printing only after the compare passes and the servo measurements are in.

## 8. Mistakes this guide is designed to prevent

- Treating a thrust bearing as if it held the turret upright. It carries weight only; the tipping moment of the arm needs two radial bearings spaced apart, or it ends up in the yaw servo spline.
- Building the stack from the nominal servo size and finding that the yaw servo case reaches under the bearings. The yaw servo lid must stay below the deck top (39.4). Check this first when a servo value changes.
- Clamping a servo rigidly in two places. Each servo is screwed down last, after its horn is fixed to the part it drives, so that it centres itself.
- Forgetting that the upper arm (176) and forearm (170) only fit a 170 part box when rotated 45 degrees. Export them in the link frame, not in the print orientation.
- Thinning the wall around a servo pocket to save mass. The 4 mm wall under the elbow servo was the most stressed place in the arm (`docs/TOPOLOGY_STUDY.md`). Keep `block_wall` at 6.