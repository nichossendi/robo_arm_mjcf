# Topology optimisation of the printed parts: assessment and decision

| Project | Part | Date | Status |
|---|---|---|---|
| robo_arm_mjcf | CAD part 1 (upper arm, forearm, turret cheeks) | 26/10/2026 | Decided: topology optimisation not adopted. Local reinforcement of the upper arm adopted |

**Tools:** Python 3.10, NumPy, SciPy (sparse finite elements, eigenvalues), CadQuery (3D reference model), Matplotlib; `src/robo_arm_mjcf/topopt.py`, `src/robo_arm_mjcf/topo_problems.py`, `scripts/topology_study.py`.

![Designs compared](figures/topology_designs.png)

*Figure 1: Designs compared on one model. Black: regions every design keeps solid (horn hubs, servo blocks, screw bosses). Grey: what each design puts in the region it may change. Left to right: upper arm, forearm, one turret cheek.*

**Objective.** Should the printed parts be topology optimised to reduce mass while keeping or improving stiffness and strength? This question had seven conditions: manufacturing complexity must not rise much, whatever the print process, support removal and heat treatment must not become much harder, thermal mass and heat dissipation must stay manageable, damping must not be lost and resonance must not rise much, stress must not concentrate and fatigue must not worsen under dynamic loads and the CAD-to-URDF/MJCF pipeline must not become more complex. This study compares a topology-optimised design with the current one on all of these and decides.

**Methodology.** The upper arm, the forearm and the turret cheeks are plates of constant thickness loaded in their own plane, so each was modelled as a 2D plane-stress problem: a raster of its profile on a 0.25 mm grid (0.5 mm for the optimisation), extruded through its thickness. The finite-element code was checked against beam theory: a cantilever's tip deflection agrees with Timoshenko theory within 2% and its first natural frequency with Euler-Bernoulli theory within 2% (`tests/test_topopt.py`).

Loads come from the mass model at the five extreme task poses. At the elbow block the upper arm carries 234 g of distal mass and the elbow moment (up to 207 N.mm, matching the 0.209 N.m elbow torque of `docs/DESIGN.md`). The forearm carries 130 g at the wrist. Each cheek carries half the arm plus one shoulder servo. Stiffness was judged at the static load and stress at twice the static load. That dynamic factor is an assumption, chosen to cover about 1 g of tool acceleration on top of gravity.

The material model is print-aware, which matters more than any other choice here. An FDM part is solid only within one wall (1.2 mm, three perimeters) of every edge. Inside it is two 1.2 mm skins and 25% infill, about 43% dense. Stiffness and mass were taken from that and stress was read in the material itself. PETG properties were used: modulus 2.2 GPa, tensile strength 53 MPa, glass transition 81 °C (makeitfrom). Fatigue was judged with the rule recommended for printed PLA when no test data exist: the endurance limit at 2 million cycles is 10% of the tensile strength with the maximum stress of the cycle governing (Ezeh and Susmel 2018). With a printed strength assumed at 30 MPa, the allowable is 3 MPa. Stress at sharp internal corners is singular in a linear model. In this model the peak at the elbow pocket corner rose from 2.8 to 5.2 MPa as the grid was refined. So fatigue was judged on the stress averaged over a 0.5 mm radius (the Theory of Critical Distances, shown to work for notched printed PLA by Ezeh and Susmel 2020. The 0.5 mm length is an assumption and results at 1.0 mm are also given). That averaged stress converges (2.41 to 2.57 MPa between the 0.25 and 0.125 mm grids). These criteria became requirement P-06: a fatigue margin of at least 1.5.

The topology-optimised designs used the standard minimum-compliance formulation (SIMP, penalty 3, density filter 1.5 mm, optimality-criteria update, 120 iterations), run at four material budgets per link and three per cheek, and thresholded to a 0/1 design. The current design and simple alternatives were scored on the same model: R4 fillets at the beam junctions, beams 12, 20 and 24 mm high and, for the upper arm, a 6 mm wall around the elbow servo pocket instead of 4 mm. Every design was scored on printed mass, stiffness, deflection at the joint, notch stress and fatigue margin, first natural frequency with the carried masses, printed edge length, number of holes, thinnest member, and the change in shoulder utilisation (F-03) from its mass. The full table is `reports/topology_study.md`. The data are in `results/topology/summary.csv`.

**Results.** Figure 2 plots printed mass against compliance and Table 1 gives the deciding rows.

![Mass against stiffness](figures/topology_mass_stiffness.png)

*Figure 2: Printed mass against compliance (sum over five poses, lower is stiffer) for the two links. Triangles: topology optimised, squares: simple changes, star: adopted.*

| Part | Design | Printed mass g | Stiffness change | Fatigue margin | First mode Hz | Edge length change | Holes | Thinnest member mm | Shoulder utilisation change |
|---|---|---|---|---|---|---|---|---|---|
| upper arm | Deafult design | 20.68 | 0.0% | 1.25 | 26.6 | 0.0% | 6 | 16.0 | 0.0 |
| upper arm | SIMP volume 0.26 | 20.17 | +28.8% | 1.36 | 35.2 | +78.7% | 11 | 0.5 | -0.0001 |
| upper arm | SIMP volume 0.39 | 23.54 | +44.2% | 1.36 | 42.4 | +98.5% | 18 | 1.0 | 0.0017 |
| upper arm | pocket wall 6 + fillets R4 (adopted) | 22.28 | +61.6% | 2.0 | 27.6 | +1.2% | 6 | 16.0 | 0.002 |
| forearm | Deafult design | 21.65 | 0.0% | 2.47 | 34.1 | 0.0% | 6 | 16.0 | 0.0 |
| forearm | SIMP volume 0.27 | 20.91 | +177.9% | 4.53 | 57.1 | +138.7% | 15 | 1.12 | -0.0026 |
| forearm | beam 20 high | 23.86 | +76.6% | 3.91 | 45.4 | -1.5% | 6 | 20.0 | 0.0049 |
| cheek | Default design | 7.13 | 0.0% | 7.76 | 453.4 | 0.0% | 5 | 9.0 | 0.0 |
| cheek | SIMP volume 0.25 | 4.61 | -15.3% | 6.3 | 297.9 | +11.6% | 6 | 8.49 | 0.0 |

*Table 1: Selected designs (all rows in `reports/topology_study.md`). Fatigue margin: 3 MPa allowable divided by the notch stress at twice the static load; P-06 asks for at least 1.5. Shoulder utilisation of the default design: 0.634.*

Six findings decided the question.

1. *The parts are sized by what they hold, not by the loads.* The default upper arm deflects 0.27 mm at the elbow and the forearm 0.22 mm at the wrist under the static load. Half a degree of servo deadband (A-04) at the shoulder moves the tool by about 2.0 mm at 230 mm reach, so the links contribute about a tenth of the position error. Stress in the beams is low. The hubs, blocks and pockets are set by the servos and screws.
2. *Printing already lightens the parts.* A printed beam is a sandwich: solid perimeters along its edges, where bending stress is highest and a sparse core. Cutting holes into it replaces 43%-dense core with solid perimeters around each hole. That is why the best upper arm optimisation saves only 2.4% of printed mass for +29% stiffness and why the forearm optimisations get their stiffness from material placed along the full 28 mm envelope height rather than from saving mass.
3. *The mass at stake does not matter to the torque.* One gram changes shoulder utilisation by 0.0007 on the upper arm and 0.0023 on the forearm. The largest saving of any optimised link changes it by 0.0026, against a utilisation of 0.634. The cheeks sit on the turret and do not change it at all.
4. *The stress that matters is where the optimiser cannot go.* The highest fatigue stress of the arm is in the 4 mm wall under the elbow servo pocket, at the pocket corner: margin 1.25, below P-06. That wall holds the servo and is not design space. Every upper arm optimisation leaves the margin at 1.36, because minimum-compliance optimisation does not see stress. A 6 mm wall with R4 junction fillets raises it to 2.0 and the stiffness by 62%, for 1.6 g and no new features. Corner reliefs at the pocket were also tried and made the stress worse (they thin the wall).
5. *The optimised link designs fail the printing rules.* After thresholding, all but the heaviest forearm design contain members of 0.5 to 1.8 mm (P-02 asks for 2.0 and a printed member needs two perimeters, 2.4). They have 5 to 13 more holes and 72 to 139% more edge length, which means more print time, more seams and retractions, more profiles to draw in Fusion 360 and larger meshes. Turning them into a printable design would need a manual redraw with a minimum member size, which removes part of the gain.
6. *The dynamic behaviour is already safe without them.* The first in-plane mode of the links is 27.6 Hz (upper arm, adopted) and 34.1 Hz (forearm), against about 5.7 Hz for the elbow joint mode on the servo's position-loop stiffness. That separation is nearly five times, so the links do not resonate with the joint control. Optimisation would raise the link modes further, which helps nothing that is a problem.

| Condition set by the author | Topology optimised (best case) | Adopted change (6 mm pocket wall, R4 fillets) |
|---|---|---|
| Manufacturing complexity | the designs stay plain extrusions printed flat, so the print process needs nothing new, but there are 72 to 139% more printed edge, 5 to 13 more holes,and members below 2 mm that need a manual redraw | none: one dimension changed, four fillets in the existing sketch |
| Support removal | none needed in either case (holes run along the print axis), more edges to deburr | unchanged |
| Heat treatment (annealing, if used) | thin members beside thick blocks shrink unevenly, so the risk of warping rises | unchanged |
| Thermal mass and heat dissipation | the servo pockets and screw bosses are non-design and keep their material, so the heat path from the servos is unchanged. A printed part is a poor heat sink either way (PETG 0.29, PLA 0.13 W/m.K). What matters is that the material near a servo stays below its glass transition, so PETG (81 °C) is preferred over PLA (60 °C) | 1.6 g more material at the elbow servo |
| Damping and resonance | link modes rise (to 35 to 67 Hz), joint damping comes from the servo gear trains, not the plates. Material damping was not quantified | link mode 26.6 to 27.6 Hz, nearly five times the joint mode |
| Stress concentration and fatigue | fatigue margin 1.36 on the upper arm (below the 1.5 of P-06), new nodes and thin members | margin 1.25 to 2.0 |
| CAD-to-URDF/MJCF pipeline | more triangles in the visual meshes, non-convex shapes if meshes are used for collision, inertia comes from the CAD in either case | unchanged |

*Table 2: Conditions against the best topology-optimised design and the adopted change.*

**Decision.** Topology optimisation is not adopted for CAD part 1. The links and cheeks are not limited by stress, stiffness or mass, the printed sandwich already places material where bending needs it and the optimised link designs fail the fatigue requirement on the upper arm and the wall rule almost everywhere, with a large increase in print and modelling work. The analysis found the actual weak point instead and the design now carries a 6 mm wall around the elbow servo pocket with R4 fillets at the upper arm beam junctions (`cad_params.BLOCK_WALL`, `JUNCTION_FILLET`). That change was checked in the 3D reference model: all checks pass and there is still no interference over the 25 poses (`reports/cad_build.md`). The forearm hub fillet gave no measurable benefit and was not added. The cheek optimisation is clean and printable (thinnest member 8.5 mm) and saves 2.5 g per cheek, but turret mass does not enter the torque check, so it was not adopted either. It is recorded here in case turret mass ever matters on a mobile base.

**Rule for CAD part 2.** The wrist bracket and the gripper fingers are the parts where optimisation could pay: they sit at the end of the arm, where a gram costs most torque, and the fingers are loaded in bending by the grip force. Each will be run through the same study and topology optimisation will be adopted for a part only if all of the following hold.

1. The part is limited by its loads: fatigue margin below 1.5, deflection above a quarter of the servo-induced error at that point or a mass moment worth at least 0.02 of utilisation on any joint.
2. The interpreted design (redrawn with a minimum member of 2.4 mm) still passes P-02 and P-06.
3. It stays a plain extrusion along the print axis, so it needs no support material.
4. Printed edge length rises by no more than 50% and there are no more than four extra holes.

**Relevance to robotics.** Topology optimisation is often presented as a default step for lightweight robot structures. This study shows why it has to be judged against how the part is made and what limits it. For FDM parts the slicer already makes a sandwich structure, hobby-servo arms are limited by their actuators rather than their structure and a stress-blind optimiser can miss the point that actually fails. A print-aware model, a fatigue criterion and an explicit adoption rule turned a request for an optimised shape into a smaller, better-targeted design change.

## Limitations

- 2D plane-stress model: out-of-plane bending and the torsion from the forearm's 16.4 mm hub offset are not modelled and the elbow servo case, which would stiffen the pocket walls, is left out (conservative).
- Material and fatigue values are literature values and assumptions (printed strength 30 MPa, endurance at 10% of it, critical distance 0.5 mm, dynamic factor 2). Layer orientation is not modelled. The links print with their plane on the bed, so the in-plane loads run along the layers.
- The optimised designs are thresholded density fields, not interpreted CAD. A redraw would change their numbers somewhat, in the direction of more mass.
- Damping was not quantified. The base and the turret plate are 3D parts and were not modelled. The base does not move and the turret plate moves only in yaw close to the axis.

## Sources

- O. H. Ezeh and L. Susmel, "On the fatigue strength of 3D-printed polylactide (PLA)", Procedia Structural Integrity 9 (2018) 29-36. [White Rose eprint](https://eprints.whiterose.ac.uk/id/eprint/133457/)
- O. H. Ezeh and L. Susmel, "On the notch fatigue strength of additively manufactured polylactide (PLA)", International Journal of Fatigue 136 (2020) 105583. [White Rose eprint](https://eprints.whiterose.ac.uk/id/eprint/158161/)
- L. Susmel and A. Ahmed, "A material length scale-based methodology to assess static strength of notched additively manufactured polylactide (PLA)", Fatigue and Fracture of Engineering Materials and Structures 41 (2018) 2071-2098. [White Rose eprint](https://eprints.whiterose.ac.uk/id/eprint/123322/)
- PLA and PETG material properties. [makeitfrom.com](https://www.makeitfrom.com/compare/Polylactic-Acid-PLA-Polylactide/Glycol-Modified-Polyethylene-Terephthalate-PETG-PET-G)
- E. Andreassen, A. Clausen, M. Schevenels, B. S. Lazarov and O. Sigmund, "Efficient topology optimization in MATLAB using 88 lines of code", Structural and Multidisciplinary Optimization 43 (2011) 1-16 (the SIMP formulation followed).