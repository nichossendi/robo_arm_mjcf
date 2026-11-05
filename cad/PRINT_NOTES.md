# PRINT_NOTES

Status: **CAD parts 1 and 2, draft.** Part 1 written 26/10/2026, part 2 added 29/10/2026. Nothing here has been printed. The print service has not been chosen, so the build volume (assumed 180 x 180 mm bed, 170 mm part limit), the material list (PLA, PETG) and the achievable tolerance are all assumptions (requirements P-01, P-03, P-04). Update this file when a service is chosen.

## Parts and orientation

| Part | File | Axis-aligned extents (mm) | Print orientation | Notes |
|---|---|---|---|---|
| Base | `cad/generated/base.stl` (reference) | 100 x 100 x 58.4 | plate flat on the bed, deck and bearing housing on top | **needs support under the deck** (it sits 24 mm above the plate on four 10 mm posts, with a 41 x 20 mm servo opening through it). The housing prints upright on the deck, where it crosses the deck servo opening it bridges about 20 mm. The support must come out of the plate opening and the deck opening |
| Turret | `turret.stl` | 86 x 72 x 72.6 | spigot down on the bed, cheeks up | the plate stands on the 30 mm spigot, 19.6 mm above the bed, so **support under the plate** is needed. The 24 mm spigot floor and the 41.3 mm top edge of each cheek opening are bridges. Printing on its side is the alternative but makes the spigot oval and puts layer lines across the cheek loads. Orientation to be agreed with the service |
| Upper arm | `upper_arm.stl` | 176 x 32.3 x 10 | on its side (10 mm thick dimension up), **rotated 45 degrees about the vertical axis** | 176 mm does not fit a 170 mm axis-aligned part limit, rotated, the footprint is 136.1 mm |
| Forearm | `forearm.stl` | 170 x 28 x 26.4 | on its side, rotated 45 degrees about the vertical axis | footprint 131.7 mm. The jog is printed flat, which keeps all layers in the load direction of the beam. The wrist servo pocket runs vertical, so it needs no support |
| Wrist bracket | `wrist_bracket.stl` | 58 x 34.5 x 23.9 | side plate and hub flat on the bed (tool frame y up) | the roll plate stands 23.9 high on the side plate; no support. The roll servo opening and the horn pilots run vertical |
| Gripper body | `gripper_body.stl` | 50 x 42.6 x 49.3 | upside down: guide block bottom on the bed, top plate up (tool axis vertical) | channels, slots, the open centre and the pinion cavity all run along y or u. The channels are horizontal tunnels 6.6 high and **need support or a bridged roof**: ask for bridging (the roof is 10.6 wide). The ledge and the top plate each bridge 32.6 between the bay end walls; that is within normal bridging for PETG, but ask the service and accept support under the top plate if they prefer (it comes out through the open sides of the bay). Print in PETG for the sliding channels |
| Finger (two) | `finger.stl` | 40 x 25.5 x 42 | outer face (tool frame y = 18) on the bed | layers run across the blade's bending direction would be weak, so the blade's 8 mm is printed as layers stacked through its thickness: bending of the blade then loads the perimeters along its length. The rack teeth stand vertical (good tooth shape). No support |
| Pinion | `pinion.stl` | dia 19 x 7.5 | flat, hub up | module 1 teeth are at the limit of FDM detail: 0.4 mm nozzle at most, 0.1 to 0.15 mm layers. A bought metal m1 17-tooth pinion with an adapter is the fallback |

The generated STL files are the reference model (not the Fusion master). Send the STL exported from the Fusion master, after `scripts/build_cad.py --compare` passes.

Overhangs steeper than 45 degrees, flagged and not avoided: the deck underside of the base, the underside of the turret plate around the spigot, the spigot floor, the top edges of the servo openings in the cheeks and the nut pockets on the cheek inner faces and the upper-arm block (their axes lie horizontal when the links print on their side). Ask the service whether supports are included in the quote.

The bearing seats (base housing bore 42, turret spigot 30) are printed with their axes vertical, which keeps them round.

The gripper is the only place with sliding printed surfaces (racks in channels, 0.3 clearance per side). Print the gripper body and the fingers in the same material and orientation as the fit coupon below and try the racks dry before any lubricant.

## Materials

PLA (density about 1.24 g/cm3) or PETG (about 1.27). PETG is preferred for the links, the turret cheeks and the spigot (less brittle at the 3 to 4 mm walls); PLA is acceptable for a fit test. The torque analysis does not depend on the material. Strength and deflection are not analysed.

Minimum wall 2.0 mm (P-02). The thinnest structural features are the 3 mm spigot wall and the 4 mm cheeks and plates. Print with 3 perimeters (1.2 mm) and 25 to 30 % infill. The mass estimate in `reports/cad_build.md` uses 1.2 mm and 25 %. These are assumptions, not results.

## Clearances and fits

0.30 mm per side is used in every servo pocket (P-04). **This is a guess for an unknown printer.** The bearing seats are drawn at nominal size (housing bore 42.0, spigot 30.0) and need a light press fit that depends on the printer. The first order includes a coupon:

- servo-shaped openings at 0.10, 0.20, 0.30, 0.40 and 0.50 mm per side.
- holes 3.3, 3.5, 4.0, 4.4 and 4.6 mm for the M4 screws. and 2.0, 2.2 and 2.4 mm pilots for the horn screws.
- five rings with bores 41.8, 41.9, 42.0, 42.1 and 42.2 mm and five pins 29.8, 29.9, 30.0, 30.1 and 30.2 mm, to choose the bearing fits with a real 6806.
- micro servo openings at 0.2, 0.3 and 0.4 mm per side, 1.4, 1.6 and 1.8 mm pilots for the M2 screws and a 30 mm rack channel at 0.2, 0.3 and 0.4 mm per side with a short rack bar, printed in the gripper body's orientation.

Pick the values from the coupon and edit the Fusion parameters `clr`, `bearing_D` and `bearing_d` (the seat sizes).

## Fasteners (provisional)

| Use | Fastener | Count | Check |
|---|---|---|---|
| Yaw servo into the deck | M4 thread-forming (self-tapping) screws through the servo flange, driven from below through the plate opening, pilot depth 7.4 mm in the 9.4 mm deck, flange 2.5 mm, so the screw must be shorter than 9.9 mm under the head | 4 | pilot hole dia 3.3 |
| Shoulder servos (two) and elbow servo into the cheeks and the upper-arm block | M4 screws with hex nuts (nut 7 mm across flats, 3.2 mm thick) | 12 screws, 12 nuts | pockets 7.3 mm across flats, 1.8 mm deep in the 4 mm cheeks (the nut stands 1.4 mm proud) |
| Horns to the printed parts | the self-tapping horn screws supplied with the servos, driven from the horn side, plus the horn centre screw | 4 + 1 per joint | pilot holes dia 2.2 (yaw: in the spigot floor, centre screw through the 8 mm access hole) |
| Base to the mounting surface (M-01) | M4 | 4 | holes dia 4.5 on an 80 mm square |
| Micro servos into the forearm, wrist bracket and gripper body | M2 self-tapping screws supplied with the servos, through the single hole at each flange end | 2 per servo, 6 | pilot holes dia 1.6 |
| Micro horns to the wrist bracket hub, the gripper body top plate and the pinion | M2 self-tapping horn screws, driven from the horn side | 2 per horn, 6 | pilots dia 1.6 |
| Micro horn centre screws | M2, longer than supplied where the screw passes through a part: wrist bracket hub 4 mm and pinion 7.5 mm thicker (the gripper body top plate has a 6 mm recess for the head) | 3 | holes dia 2.6 |

M4 screws are not supplied with the servos. Check what comes in the bag before ordering. The length of each screw is decided from the measured servo and the deck and cheek thicknesses when the real parts are in hand.

## Purchased parts that these parts depend on

| Part | Status |
|---|---|
| MG996R x 4 (yaw, shoulder x 2, elbow) | in stock, 26/10/2026, dimensions of the real part not yet measured |
| MG90S x 2 positional, SG90 x 1 | to be bought. The positional version must be confirmed (see `docs/SERVO_SPECS.md`). Outline not yet measured (`cad/micro_servo_measurements.csv`) |
| Deep-groove ball bearing 6806-2RS (30 x 42 x 7) x 2 | **availability not checked**; 61806 has the same dimensions |
| M4 screws, M4 nuts, M2 screws | not yet checked. The M2 screws come with the micro servos, the longer centre screws do not |

## Open items

1. Replace the eleven provisional MG996R values (`cad/servo_measurements.csv`) and the ten provisional micro servo values (`cad/micro_servo_measurements.csv`) with measurements.
2. Choose a print service and update the part limit, materials and tolerance.
3. Confirm the two bearings or choose another size and redo the J1 stack (`docs/CAD_SPEC.md` section 4).
4. Confirm the print orientation of each part with the service, including the 45 degree rotation of the two links and the bridged channel roofs of the gripper body.
5. Decide between a printed and a bought pinion after the coupon.