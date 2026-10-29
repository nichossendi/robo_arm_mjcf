# PRINT_NOTES

Status: **CAD part 1, draft.** Written 26/10/2026. Nothing here has been printed. The print service has not been chosen, so the build volume (assumed 180 x 180 mm bed, 170 mm part limit), the material list (PLA, PETG) and the achievable tolerance are all assumptions (requirements P-01, P-03, P-04). Update this file when a service is chosen.

## Parts and orientation

| Part | File | Axis-aligned extents (mm) | Print orientation | Notes |
|---|---|---|---|---|
| Base | `cad/generated/base.stl` (reference) | 100 x 100 x 58.4 | plate flat on the bed, deck and bearing housing on top | **needs support under the deck** (it sits 24 mm above the plate on four 10 mm posts, with a 41 x 20 mm servo opening through it). The housing prints upright on the deck; where it crosses the deck servo opening it bridges about 20 mm. The support must come out of the plate opening and the deck opening |
| Turret | `turret.stl` | 86 x 72 x 62.6 | spigot down on the bed, cheeks up | the plate stands on the 30 mm spigot, 19.6 mm above the bed, so **support under the plate** is needed; the 24 mm spigot floor and the 41.3 mm top edge of each cheek opening are bridges. Printing on its side is the alternative but makes the spigot oval and puts layer lines across the cheek loads. Orientation to be agreed with the service |
| Upper arm | `upper_arm.stl` | 176 x 32.3 x 10 | on its side (10 mm thick dimension up), **rotated 45 degrees about the vertical axis** | 176 mm does not fit a 170 mm axis-aligned part limit, rotated, the footprint is 136.1 mm |
| Forearm | `forearm.stl` | 170 x 28 x 26.4 | on its side, rotated 45 degrees about the vertical axis | footprint 131.7 mm; the jog is printed flat, which keeps all layers in the load direction of the beam |

The generated STL files are the reference model (not the Fusion master). Send the STL exported from the Fusion master, after `scripts/build_cad.py --compare` passes.

Overhangs steeper than 45 degrees, flagged and not avoided: the deck underside of the base, the underside of the turret plate around the spigot, the spigot floor, the top edges of the servo openings in the cheeks and the nut pockets on the cheek inner faces and the upper-arm block (their axes lie horizontal when the links print on their side). Ask the service whether supports are included in the quote.

The bearing seats (base housing bore 42, turret spigot 30) are printed with their axes vertical, which keeps them round.

## Materials

PLA (density about 1.24 g/cm3) or PETG (about 1.27). PETG is preferred for the links, the turret cheeks and the spigot (less brittle at the 3 to 4 mm walls). PLA is acceptable for a fit test. The torque analysis does not depend on the material. Strength and deflection are not analysed.

Minimum wall 2.0 mm (P-02); the thinnest structural features are the 3 mm spigot wall and the 4 mm cheeks and plates. Print with 3 perimeters (1.2 mm) and 25 to 30 % infill. The mass estimate in `reports/cad_build.md` uses 1.2 mm and 25 %. These are assumptions, not results.

## Clearances and fits

0.30 mm per side is used in every servo pocket (P-04). **This is a guess for an unknown printer.** The bearing seats are drawn at nominal size (housing bore 42.0, spigot 30.0) and need a light press fit that depends on the printer. The first order includes a coupon:

- servo-shaped openings at 0.10, 0.20, 0.30, 0.40 and 0.50 mm per side;
- holes 3.3, 3.5, 4.0, 4.4 and 4.6 mm for the M4 screws, and 2.0, 2.2 and 2.4 mm pilots for the horn screws;
- five rings with bores 41.8, 41.9, 42.0, 42.1 and 42.2 mm and five pins 29.8, 29.9, 30.0, 30.1 and 30.2 mm, to choose the bearing fits with a real 6806.

Pick the values from the coupon and edit the Fusion parameters `clr`, `bearing_D` and `bearing_d` (the seat sizes).

## Fasteners (provisional)

| Use | Fastener | Count | Check |
|---|---|---|---|
| Yaw servo into the deck | M4 thread-forming (self-tapping) screws through the servo flange, driven from below through the plate opening, pilot depth 7.4 mm in the 9.4 mm deck, flange 2.5 mm, so the screw must be shorter than 9.9 mm under the head | 4 | pilot hole dia 3.3 |
| Shoulder servos (two) and elbow servo into the cheeks and the upper-arm block | M4 screws with hex nuts (nut 7 mm across flats, 3.2 mm thick) | 12 screws, 12 nuts | pockets 7.3 mm across flats, 1.8 mm deep in the 4 mm cheeks (the nut stands 1.4 mm proud) |
| Horns to the printed parts | the self-tapping horn screws supplied with the servos, driven from the horn side, plus the horn centre screw | 4 + 1 per joint | pilot holes dia 2.2 (yaw: in the spigot floor, centre screw through the 8 mm access hole) |
| Base to the mounting surface (M-01) | M4 | 4 | holes dia 4.5 on an 80 mm square |
| Wrist interface | M3 | 4 | placeholder |

M4 screws are not supplied with the servos, check what comes in the bag before ordering. The length of each screw is decided from the measured servo and the deck and cheek thicknesses when the real parts are in hand.

## Purchased parts that these parts depend on

| Part | Status |
|---|---|
| MG996R x 4 (yaw, shoulder x 2, elbow) | in stock per the author, 26/10/2026. Dimensions of the real part not yet measured |
| MG90S x 2 positional, SG90 x 1 | to be bought. The positional version must be confirmed (see `docs/SERVO_SPECS.md`) |
| Deep-groove ball bearing 6806-2RS (30 x 42 x 7) x 2 | **availability not checked**. 61806 has the same dimensions |
| M4 and M3 screws, M4 nuts | not yet checked |

## Open items

1. Replace the eleven provisional servo values with measurements (`cad/servo_measurements.csv`).
2. Choose a print service and update the part limit, materials and tolerance.
3. Confirm the two bearings, or choose another size and redo the J1 stack (`docs/CAD_SPEC.md` section 4).
4. Confirm the print orientation of each part with the service, including the 45 degree rotation of the two links.