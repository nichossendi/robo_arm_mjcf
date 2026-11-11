# SERVO_SPECS

Status: (datasheet findings and the actuator recommendation, `docs/ACTUATORS.md`). Values are **supplier listing claims** from Neriko Electronics, pasted on 26/11/2026 and re-read on the product pages the same day. For the MG996R they were compared with one independent datasheet (a copy of the TowerPro datasheet hosted by Cornell ECE, read 2026-10-26). Nothing here is a bench value. Hobby-servo listings are often optimistic, which is why the design uses a usable-torque derating (assumption A-01 in `docs/PROTOCOL.md`, nominal 0.6, range 0.4 to 0.8).

Source code: `src/robo_arm_mjcf/servos.py` (`CATALOGUE`). The values below match it.

## Listed values

| | MG996R | SG90 | MG90S |
|---|---|---|---|
| Listing | [link](https://nerikoelectronics.com/product/servo-mg996-13kg-180-degree-high-quality-UPYsqZ) | [link](https://nerikoelectronics.com/product/sg90-micro-servo-k2Jj0j) | [link](https://nerikoelectronics.com/product/mg90s-mg-90s-metal-gear-micro-servo-motor-BwnXse) |
| Price on 26/10/2026 | UGX 25,000 | UGX 10,000 | UGX 20,000 |
| Stock on 26/10/2026 | in stock | not recorded | author will buy the positional type |
| Stall torque at 4.8 V (kg.cm) | 9 | 2.0 | 1.8 |
| Stall torque at 6 V (kg.cm) | 11 | 2.2 | 2.2 (listed as "max stall torque") |
| Speed at 4.8 V (s per 60 deg) | 0.19 | 0.09 | 0.10 |
| Speed at 6 V (s per 60 deg) | 0.18 | 0.08 | not listed |
| Travel (listed) | 180 deg | 180 deg | see conflict 2 |
| Operating voltage | 4.8 to 6 V | 4.8 to 6 V | 4.8 to 6 V |
| Gear | metal | plastic | metal |
| Dead band (listed) | 5 us | 7 us | not listed |
| Mass | 55 g | 10.5 g | 13.4 g |
| Dimensions (mm) | 40.7 x 19.7 x 42.9 | 22.8 x 12.2 x 28.5 | not listed |

Derived values (1 kg.cm = 0.0980665 N.m, computed by `src/robo_arm_mjcf/servos.py`; `tests/test_servos.py` checks the conversion constant, the MG996R value, the voltage interpolation and the derating and the SG90 and MG90S rows follow from the same function):

| | MG996R | SG90 | MG90S |
|---|---|---|---|
| Stall torque at 6 V (N.m) | 1.079 | 0.216 | 0.216 |
| Usable torque at 6 V, derate 0.6 (N.m) | 0.647 | 0.129 | 0.129 |
| Static torque allowed by F-03 (usable / 1.5) (N.m) | 0.431 | 0.086 | 0.086 |
| No-load speed at 6 V (deg/s) | 333 | 750 | 600 (the 4.8 V value, 6 V not listed) |

## Listing against the datasheet (MG996R only)

| | Listing | Datasheet | What the design uses |
|---|---|---|---|
| Stall torque at 4.8 V / 6 V (kg.cm) | 9 / 11 | 9.4 / 11 | listing (the lower value at 4.8 V) |
| Speed at 4.8 V / 6 V (s per 60 deg) | 0.19 / 0.18 | 0.17 / 0.14 | listing (slower) |
| Travel | 180 deg | about 120 deg | **120 deg** |
| Stall current at 6 V | not listed | 2.5 A | datasheet |
| Running current at 6 V | not listed | 0.9 A | datasheet |
| Mass, size | 55 g, 40.7 x 19.7 x 42.9 mm | consistent | listing |

Mass, size and torque agree. The travel differs by a third, and it matters: the base yaw needs 99.5 degrees at the recommended layout (see `docs/DESIGN.md`), which fits 120 degrees but would not fit a 90 degree servo. The design therefore uses 120 degrees for every joint until the parts are measured. The datasheet is a single document for a servo that is also sold by many clones. The part Neriko ships may differ from it.

## Conflicts and gaps in the listings (resolve before relying on the numbers)

1. **MG996R: "13kg" in the product URL against 9 / 11 kg.cm in the listed specification.** The design uses the lower, listed values. A 13 kg.cm claim would not be credible next to an 11 kg.cm specification.
2. **MG90S: "continuous 0-360 degrees" and "positional 0 to 180 degrees" are both listed.** A continuous-rotation servo cannot hold a position. Some sellers sell both variants under one name. Check the received part before using it for the wrist or gripper (command two different angles; see the checklist). The positional type will be bought. Check the received part anyway. If it is continuous rotation, replace it with an SG90 or an MG90S sold as positional.
3. **MG90S: no 6 V speed and no dimensions.** The 4.8 V speed is used at 6 V (conservative). The CAD uses one micro servo outline for the MG90S and the SG90, from the SG90 text sources and typical values (next section); it must be measured.
4. **Stall current is not listed for any of the three.** The MG996R datasheet gives 2.5 A stall and 0.9 A running at 6 V. For the SG90 and MG90S nothing was checked, measure them.
5. **Travel is listed as 180 degrees for all three, but the MG996R datasheet says about 120 degrees.** The author checked the official datasheet on 26/10/2026 and confirmed 120 degrees. The design uses 120 degrees for every joint, including the micro servos, for which no datasheet was checked, until the parts are measured.
6. **Dead band is listed in microseconds of pulse width.** Converting to degrees depends on the pulse range of the servo. With common ranges (about 11 us per degree) 5 us is roughly 0.4 to 0.6 degrees, consistent with the nominal 0.5 degrees of assumption A-04. This conversion is itself an assumption.

## MG996R dimensions used by the CAD (provisional)

Only the body size (40.7 x 19.7 x 42.9 mm) comes from a text source. The datasheet outline drawing is an image that could not be read. The CAD therefore uses typical values for this servo family for the eleven dimensions below, marked `PROVISIONAL` in `src/robo_arm_mjcf/cad_params.py`. **They are not measured and must be replaced before any part is printed.** Read them from the outline drawing on page 2 of the datasheet or measure the part with calipers and enter them in `cad/servo_measurements.csv`. `python scripts/build_cad.py --servo-csv cad/servo_measurements.csv` then rebuilds the stack and reports whether the design still closes.

| Dimension | Value used | How to measure |
|---|---|---|
| Output spline boss height above the case lid | 5.0 mm | depth gauge end of the calipers |
| Output shaft to the nearer end of the body | 10.0 mm | calipers, not the flange |
| Case bottom to the flange underside | 27.0 mm | calipers |
| Flange thickness | 2.5 mm | calipers |
| Flange overall length | 54.0 mm | calipers |
| Mounting hole spacing along the long axis | 49.5 mm | calipers, centre to centre |
| Spacing of the two holes at one end | 10.0 mm | calipers |
| Mounting hole diameter | 4.5 mm | pin gauge or drill shank |
| Horn stack above the spline end | 3.0 mm | calipers with the horn mounted |
| Horn disc diameter | 22.0 mm | calipers |
| Radius of the horn screw circle | 9.0 mm | calipers across opposite holes, halved |

If the real servo differs, the stack levels in `docs/CAD_SPEC.md` section 4 change. The yaw servo lid must stay below the lower bearing seat and the horn must fit inside the 24 mm turret spigot. The build script checks both. If the horn disc is larger than 22 mm, the turret needs the next bearing size.

## Micro servo dimensions used by the CAD (provisional)

The wrist pitch and gripper (MG90S) and the wrist roll (SG90) share one outline in `src/robo_arm_mjcf/tool_params.py` (`MICRO`). Four values come from text sources. The rest are typical values for this servo size, marked `PROVISIONAL`.

| Dimension | Value used | Source or how to measure |
|---|---|---|
| Body length x width | 23.0 x 12.2 mm | Neriko SG90 listing 22.8 x 12.2, ProtoSupplies SG90 listing 23 x 12 |
| Height to the shaft top | 32.0 mm | ProtoSupplies gives 32, the Neriko SG90 listing gives 28.5 (see below) |
| Flange overall length | 32.0 mm | ProtoSupplies (32 mm across the mounting ears) |
| Output spline boss height above the lid | 6.0 mm | depth gauge end of the calipers |
| Output shaft to the nearer end of the body | 6.0 mm | calipers, not the flange |
| Case bottom to the flange underside | 16.0 mm | calipers |
| Flange thickness | 2.5 mm | calipers |
| Mounting hole spacing (one hole at each end) | 27.5 mm | calipers, centre to centre |
| Mounting hole diameter | 2.0 mm | pin gauge or drill shank |
| Horn stack above the spline end | 2.0 mm | calipers with the single-arm horn mounted |
| Horn arm span | 20.0 mm | twice the distance from the shaft axis to the arm end |
| Radius of the horn screw holes | 6.0 mm | calipers from the axis to the hole used |

**Conflict: height 28.5 or 32 mm.** The Neriko SG90 listing gives 28.5 mm and ProtoSupplies 32 mm, whether either includes the spline boss is not stated and metal-gear versions such as the MG90S are reported taller than the SG90. The CAD uses 32 mm, the larger value, because a taller servo can make a pocket too shallow and a part collide, while a shorter one only leaves a gap. If the real servos differ, enter the values in `cad/micro_servo_measurements.csv` and run `python scripts/build_cad.py --micro-csv cad/micro_servo_measurements.csv`. The tool stack (`docs/CAD_SPEC.md` section 11) and every clearance check are re-derived. Measure one MG90S and one SG90: if they differ by more than 0.5 mm in any value the model needs two outlines.

## Datasheet findings (30/10/2026)

The servos have not yet been bought and therefore, they cannot be measured. So, the dimensions were taken from the manufacturer pages (Tower Pro MG90S and SG90 product pages), AusElectronics TA0132 (SG90), ProtoSupplies and Neriko listings. The outline drawings on those pages are images that could not be read and the letters of the configure table (A to F) are not defined in text. Only values with a text source were entered in `cad/micro_servo_measurements.csv` (`measured_mm` column, the column holds datasheet values until the parts arrive): flange length 32.5, body length 22.8, body width 12.4, overall height 32.3. Every other row is blank with its source note, and the default outline in `tool_params.py` is unchanged. A build with these values (`build_cad.py --micro-csv`) passes all checks, so the design closes with the datasheet values.

**Conflicts.** Height: Tower Pro E = 32.1 (MG90S) and 32.3 (SG90) and AusElectronics 30.7 against listings of 27 to 29 mm. The smaller values appear to stop at the gear dome, the larger to include the spline, the larger is used. Mounting holes: AusElectronics gives two 2.2 mm holes per end, the model has one 2 mm hole per end. Horn and boss dimensions have no text source.

**"MG99SR".** Read as the MG996R. Its CSV (`cad/servo_measurements.csv`) was left provisional, since no readable outline was found.

**Horns (confirmed on 02/11/2026).** SG90: white single-arm, double-arm and cross. MG90S: black single-arm, double-arm and cross. MG996R: star (cross), double-arm, single-arm and round disc. The CAD assumes the single-arm horn on the micro servos (screw circle radius 6 mm) and the round disc on the MG996R (radius 9 mm). They were both confirmed on 02/11/2026. Horn dimensions are still estimates.

## Bench measurements to make when the servos arrive

Each one replaces an assumption and goes into `docs/SIM2REAL_GAP.md` with the date and method.

| Measure | How | Replaces |
|---|---|---|
| Usable travel of each servo | Sweep the command, mark the horn against a protractor | span limit (120 deg) |
| Holding torque at 6 V | Lever of known length on the horn, kitchen scale at the end, increase load until the horn slips or the servo stalls (do not hold a stall for more than a few seconds) | A-01 (derate 0.6) |
| Speed | Phone slow-motion video over a known angle | A-02 |
| Deadband and backlash | Small command reversals against a reference mark | A-03, A-04, A-05 |
| Latency | Video of an LED toggled with the command against first horn motion | A-06 |
| Stall current and running current | Multimeter in series with the servo supply, briefly | supply sizing |
| MG90S behaviour | Command two different angles and check it holds position | conflict 2 |
| Micro servo outline (MG90S and SG90) | Calipers, as in the table above | the ten provisional values |
| Shoulder pair trim, then load sharing | Unloaded arm, both shoulder servos powered at the same command. Adjust the pulse-width offset of one until the pair's supply current is lowest. Then hold a known load with one servo and with both | A-11 (`docs/DESIGN.md` section 9) |
| Mass | Kitchen scale | the catalogue masses |

## Power notes (relevant to the build phase only)

- Servos must not be powered from a laptop USB port or the ESP32 3.3 V or 5 V pins.
- **Correction to earlier advice.** An earlier note suggested that a 12 V 2 A adapter with an LM2596 buck module would make a 6 V supply of about 3 A. That was written from memory and the datasheet currents do not support it. Four MG996R servos moving at 0.9 A each draw about 3.6 A before the micro servos and each can briefly draw 2.5 A when stalled or when a joint is pushed against its load. A 12 V 2 A adapter delivers at most 24 W, which is about 3.4 A at 6 V after conversion losses in the best case and the adapter, not the buck module, becomes the limit. Treat this supply as undersized for the full arm until measured, and size it from the measured currents.
- A more comfortable target is a supply that can deliver at least 5 A at 6 V, with the output set to 6.0 V on a multimeter before any servo is connected and the servo ground tied to the ESP32 ground. Whether the current actually needed is lower (the arm rarely moves all joints at once) is a bench question, not something this document establishes.
- All results in this project are for 6.0 V. At 4.8 V the listed torques are lower (the robustness table in `reports/design_study.md` shows the effect).