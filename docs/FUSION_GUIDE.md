# FUSION_GUIDE

Status: **draft for CAD parts 1 and 2** (base, turret, upper arm, forearm; wrist bracket, gripper body, fingers, pinion). Part 1 written 26/10/2026, part 2 added 29/10/2026. Read with `docs/CAD_SPEC.md`, which holds every dimension and the reasons for them. This guide gives the order of work and the checks. Both servo outlines are provisional: build each servo as a separate body from the measured values as soon as you have them and do not print before that.

## 0. Setup

1. New design, units **mm**, **Z up** (Preferences, Default orientation: Z up). Name it `robo_arm_mjcf_cad1`.
2. Create these **user parameters** (Modify, Change parameters). The derived rows are the values the reference model computes from the others. Enter them as numbers first, then replace them by formulas once the sketches work. Rows marked PROVISIONAL are the servo values you must replace by measurements.

| Parameter | Value | Meaning |
|---|---|---|
| `L1` | 140 mm | shoulder axis to elbow axis |
| `L2` | 140 mm | elbow axis to wrist axis |
| `L3` | 130 mm | wrist axis to tool centre point |
| `z0` | 90 mm | shoulder axis height above base_link |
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

CAD part 2 adds these (same rules, `micro_*` are the micro servo values):

| Parameter | Value | Meaning |
|---|---|---|
| `micro_l` | 23 mm | micro servo body length (text source) |
| `micro_w` | 12.2 mm | micro servo body width (text source) |
| `micro_h` | 32 mm | micro servo height to the shaft top (text source, larger of two) |
| `micro_boss_h` | 6 mm | PROVISIONAL, measure |
| `micro_shaft_from_end` | 6 mm | PROVISIONAL, measure |
| `micro_flange_bottom` | 16 mm | PROVISIONAL, measure |
| `micro_flange_t` | 2.5 mm | PROVISIONAL, measure |
| `micro_hole_dx` | 27.5 mm | PROVISIONAL, measure |
| `bracket_t` | 4 mm | wrist bracket hub and side plate thickness |
| `roll_plate_u` | 44 mm | J4 axis to the roll plate face, along the tool axis |
| `pinion_m` | 1 mm | pinion module |
| `pinion_z` | 17 | pinion teeth |
| `pinion_face` | 6 mm | pinion and rack face width |
| `pinion_spacer` | 1.5 mm | pinion hub between the horn and the gear |
| `rack_len` | 42 mm | rack bar length |
| `finger_t` | 8 mm | finger blade thickness |
| `grip_closed` | 20 mm | pad gap when fully closed |
| `guide_bot` | 108.8 mm | derived: gripper body bottom along the tool axis |

3. Make eight components in the root: `base`, `turret`, `upper_arm`, `forearm`, `wrist_bracket`, `gripper_body`, `finger` (inserted twice) and `pinion`, plus a component `purchased` holding the servo and bearing envelopes. Use **joints** only for the assembly (section 6), not to place parts.
4. Origin: base and turret are modelled directly in base_link (origin on the J1 axis, in the underside of the base plate, +x forward, +y left, +z up). The links are modelled in their own link frames (origin on the proximal joint axis, +x along the link) and placed by joints. The part 2 parts are modelled in the tool frame (origin on the J4 axis, Fusion x = u along the tool axis towards the TCP, y = the J4 axis, z = w).

## 1. Purchased envelopes first (component `purchased`)

1. **MG996R**: body 40.7 x 19.7 x 37.9, flange 54 x 19.7 x 2.5 with its underside 27 above the case bottom, output boss dia 14 x 5.0 on the lid, horn disc dia 22 x 3.0 on the boss. Shaft axis 10.0 from the near end of the body (30.7 from the far end). Save as one body, copy as needed.
2. **Bearing 6806-2RS** (two): ring bore 30, OD 42, width 7.
3. **Micro servo** (MG90S twice, SG90 once): body 23 x 12.2 x 26, flange 32 x 12.2 x 2.5 with its underside 16 above the case bottom and one dia 2 hole at each end (27.5 apart), output boss dia 12 x 6 on the lid, single-arm horn 20 long x 2 thick on the boss. Shaft axis 6 from the near end of the body (17 from the far end).
4. Check each envelope against the real part with calipers before you build on it.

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
4. Access hole dia 8 through the plate on the J1 axis; wire pass-through dia 12 at (-40, 0).
5. Two cheeks, 4 thick, at y = 17.4 to 21.4 and -21.4 to -17.4, x -46 to 26, from the plate up to z = 112, R12 on the top outer corner.
6. In each cheek: servo opening x -31.0 to 10.3, z 79.85 to 100.15 (centred on z0 = 90), four dia 4.4 holes at the servo hole positions about the axis ((-35.1, +-5.0), (14.4, +-5.0) in x and z), M4 hex nut pockets, 7.3 across flats, 1.8 deep, on the inner face, flats facing +-x.
7. **Check**: volume about 50,700 mm3, bounding box x -48 to 38, y +-36, z 39.4 to 112.

## 4. Upper arm (link frame)

1. Sketch on the XZ plane at y = 0 (shoulder axis at the origin, +x along the link). Hub dia 28 extruded +-5 in y. Beam x 10 to 100, z +-8. Elbow block x 96 to 162, z +-16.15 (servo pocket half height 10.15 + `block_wall` 6), outer corners R4.15 (the straight face must reach z = +-12 for the junction fillet).
2. Junction fillets R4 (`junction_fillet`) in the sketch, at the four concave corners where the beam meets the hub (top and bottom) and the block face at x = 96 (top and bottom). Keep them in the sketch rather than as 3D fillets, so that the part stays one extrusion.
3. Hub: four dia 2.2 pilot holes through on radius 9 at 45 degrees, centre hole dia 3.4.
4. Elbow servo opening x 109 to 150.3, z +-10.15 (L1 - 31 to L1 + 10.3), sharp corners (corner reliefs were tried and raised the stress). Four dia 4.4 holes at (L1 - 35.1, +-5.0) and (L1 + 14.4, +-5.0) in x and z, with M4 nut pockets (7.3 across flats, 3.2 deep) on the -y face.
5. **Check**: bounding box x -14 to 162, y +-5, z +-16.15, volume about 31,000 mm3.

## 5. Forearm (link frame)

1. Hub dia 28, y from -21.4 to -11.4, on the elbow axis (origin). Four dia 2.2 pilot holes on radius 9, centre dia 3.4.
2. Beam in the XY plane: 10 thick, z +-8. Path: starts at x = 10 at y = -16.4, runs to x = 25, jogs linearly to y = 0 at x = 65, continues to x = L2 + 10 = 150.
3. Wrist block: x 116 to 156, z +-14, y +-5, R6. Wrist servo pocket through it, x 122.7 to 146.3 (L2 - 17.3 to L2 + 6.3), z +-6.4, two M2 pilots dia 1.6 through at x = 120.75 and 148.25, z = 0. The servo goes in from +y, flange on the +y face, shaft on x = L2 pointing to -y.
4. **Check**: bounding box x -14 to 156, y -21.4 to 5, z +-14, volume about 30,200 mm3.

## 5a. Wrist bracket (tool frame)

1. Hub: cylinder radius 11 about the J4 axis (the Fusion y axis), y from -14.5 to -10.5 (`bracket_t` 4). Centre hole dia 2.6, two pilots dia 1.6 at w = +-6 (the horn arm).
2. Side plate: u 0 to 47, w +-10, same y. Roll plate: u 44 (`roll_plate_u`) to 47, y -14.5 to 9.4, w -22.75 to 11.75.
3. Roll servo opening through the roll plate: y +-6.4, w -17.3 to 6.3. Two M2 pilots dia 1.6 at w = -19.25 and 8.25 (y = 0).
4. **Check**: bounding box u -11 to 47, y -14.5 to 9.4, w -22.75 to 11.75, volume about 5,800 mm3.

## 5b. Gripper body (tool frame)

1. Top plate: u 59.5 to 63.5, y -24.8 to 13.8, w +-9.4. Centre hole dia 6, two M2 pilots dia 1.6 at y = +-6.
2. Servo bay end walls: y -24.8 to -21.8 and 10.8 to 13.8, w +-9.4, u 63.5 to 97.2. Leave both w sides of the bay open: the gripper servo slides in from +w.
3. Ledge: u 83 to 86, y -21.8 to 10.8, w +-9.4. Cut the servo slot y -17.3 to 6.3 from w = -6.4 out through the +w edge. Two M2 pilots dia 1.6 at y = -19.25 and 8.25.
4. Guide block: u 97.2 to 108.8 (`guide_bot`), y +-25, w +-21.3. Cut, all through both y ends: two rack channels u 99.7 to 106.3, w 8.2 to 18.8 and -18.8 to -8.2, two floor slots u 106.3 to the bottom, w 10.7 to 16.3 and -16.3 to -10.7. Cut the open centre w +-5.7, y +-22.5 through the block and the pinion cavity dia 21 about the tool axis through the block.
5. **Check**: bounding box u 59.5 to 108.8, y +-25, w +-21.3, volume about 16,500 mm3. Slide the micro servo envelope in along -w with Fusion's interference check on: it must pass under the guide block top (0.7 clear of the spline).

## 5c. Finger (tool frame, finger A)

1. Rack bar: u 100 to 106, y -24 to 18, w 8.5 to 18.5. Add teeth on the w = 8.5 face with the gear add-in (module `pinion_m` 1, 20 degree pressure angle), pitch line on w = 8.5.
2. Web: u 106 to 108.8, y 2 to 18, w 11 to 16. Blade: u 108.8 to 120, y 10 to 18 (`finger_t` 8), w -7 to 16. Pad: u 120 to 140, y 10 to 18, w +-7.
3. **Check**: bounding box u 100 to 140, y -24 to 18, w -7 to 18.5, volume about 7,000 mm3 without teeth. Finger B is the same component inserted again and rotated 180 degrees about the tool axis.

## 5d. Pinion (tool frame)

1. Spur gear module 1, 17 teeth (`pinion_z`), face 6 (`pinion_face`), u 100 to 106, with the gear add-in. Hub dia 16, u 98.5 to 100 (`pinion_spacer` 1.5).
2. Centre hole dia 2.6; two M2 pilots dia 1.6 at +-6 through hub and gear.
3. **Check**: tip dia 19, pitch dia 17, volume about 1,600 mm3 as a pitch cylinder (more with teeth).

## 6. Assembly and joints

Give the assembly these revolute joints and check that the axis directions match the convention in `docs/CAD_SPEC.md` section 2:

| Joint | Axis (base_link at zero yaw) | Origin | Range used |
|---|---|---|---|
| J1 yaw | +z | (0, 0, 0) on the J1 axis | about +-55 degrees by the task, servo 120 degrees |
| J2 shoulder | +y | (0, 0, 90) | elevation measured from +x towards +z |
| J3 elbow | +y | (L1, 0, 0) in the upper arm frame | relative angle, absolute forearm elevation is th2 + th3 |
| J4 wrist pitch | +y | (L2, 0, 0) in the forearm frame | relative angle, tool angle phi = th2 + th3 + th4, -90 at the grasps |
| J5 wrist roll | +u (tool axis) | (0, 0, 0) in the tool frame | +-55 degrees available, +-45 used |
| Fingers | slider along +-y, coupled | finger A along +y, finger B along -y | 0 to 16.3 each, couple the two sliders to the pinion with a motion link (16.3 mm per 110 degrees) |

Run Fusion's interference check at the poses listed in `reports/cad_build.md` (five extreme poses and 20 task poses), none should report an interference. Follow the assembly sequences in `docs/CAD_SPEC.md` sections 6 and 15 when the parts are real: the yaw servo screws and the shoulder cheek screws are tightened last and the roll horn centre screw is driven before the gripper servo goes in.

## 7. Export and compare

1. Export each of the eight parts as STEP in the frame described in `docs/CAD_SPEC.md` section 2 (base and turret in base_link, the links in their link frames, the tool parts in the tool frame, finger A only) to one folder, named `base.step`, `turret.step`, `upper_arm.step`, `forearm.step`, `wrist_bracket.step`, `gripper_body.step`, `finger.step`, `pinion.step`. Export the fingers and pinion without teeth for the compare or expect their volumes to differ by more than the reference model's.
2. Run `python scripts/build_cad.py --compare PATH_TO_FOLDER`. It compares the volume (within 15%) and the bounding box (within 2 mm per face) of each part with the reference model. It catches a wrong dimension or a wrong frame, not every detail. A part that fails is fixed in Fusion (or the reference is corrected, with the reason recorded in `docs/CAD_SPEC.md`).
3. Export STL for printing only after the compare passes and the servo measurements are in.

### 7a. Mass properties for the simulation (S-01)

After the compare passes, assign the density that reproduces the reference masses (`cad/mass_properties_parts.csv` lists each part's mass. The reference prints use a 1.2 mm skin and 25% infill, so set Fusion's material density per part so that the body mass matches) and give the purchased envelopes their listed servo mass and 26.5 g for each bearing (6806-2RS, supplier listings give 25 to 30 g). Export one row per rigid body with the same columns as `cad/mass_properties.csv` (mass in g, centre of mass in mm, inertia about the centre in g.mm2), in the body frames of `docs/CAD_SPEC.md` section 2, to a file such as `fusion_mass.csv`. Run `python scripts/build_mjcf.py --fusion-csv fusion_mass.csv`: per-body mass within 5%, total within 2% and each centre within 2 mm or the Fusion model or the reference is corrected. When it passes, copy the Fusion table over `cad/mass_properties.csv`, export the STL meshes of each part in its body frame to `sim/meshes/` under the names in `cad/mass_properties_parts.csv` and run `python scripts/build_mjcf.py --no-export`.

## 8. Mistakes this guide is designed to prevent

- Treating a thrust bearing as if it held the turret upright. It carries weight only. The tipping moment of the arm needs two radial bearings spaced apart or it ends up in the yaw servo spline.
- Building the stack from the nominal servo size and finding that the yaw servo case reaches under the bearings. The yaw servo lid must stay below the deck top (39.4). Check this first when a servo value changes.
- Clamping a servo rigidly in two places. Each servo is screwed down last, after its horn is fixed to the part it drives, so that it centres itself.
- Forgetting that the upper arm (176) and forearm (170) only fit a 170 part box when rotated 45 degrees. Export them in the link frame, not in the print orientation.
- Closing the servo bay of the gripper body on both w sides. The gripper servo can only get in sideways, a closed bay cannot be assembled. The same goes for the pinion hub: without it the guide block top wall blocks the spline.
- Thinning the wall around a servo pocket to save mass. The 4 mm wall under the elbow servo was the most stressed place in the arm (`docs/TOPOLOGY_STUDY.md`), keep `block_wall` at 6.