# LIMITATIONS_ETHICS

Status: **07/11/2026, hand-written.** What this project does not show, how it could mislead and the safety, legal and ethical points that apply if it is built or reused. Numbers are quoted from the generated documents and checked by `scripts/audit_documents.py` (requirement R-05).

## Part 1. Limitations

### 1.1 What kind of evidence this is

* **Simulation only.** Every result comes from MuJoCo with a servo model, a friction model, an object and a camera whose parameters are assumptions (`docs/PROTOCOL.md` section 8, A-01 to A-15). None of the fifteen has been measured on hardware. The success rates are conditional on those assumptions and are not predictions for a built arm.
* **The nominal result does not discriminate.** The full system succeeded in 500 of 500 held-out episodes in each family and so did the ablations A1 and A2, so their paired differences against it are exactly zero (`docs/BENCHMARK.md`, Table 2). That says the benchmark at nominal values is saturated: it cannot rank configurations that all succeed. The randomised cells are where the system fails and they depend on ranges I chose.
* **The ranges are estimates.** The register of ranges (k = 1) is my judgement of how far a real hobby servo may be from its datasheet. The cells at k = 1.5 and k = 2 extrapolate beyond it and some parameters hit physical floors (`randomisation.LIMITS`). The lowest cell, R4 S2, succeeded in 49.6 % of episodes.
* **The planner and the gravity feed-forward are nominal, the plant is randomised.** This is a design choice recorded in the protocol amendment log. A controller that estimated or adapted to its plant would do better (`docs/CALIBRATION_EXPERIMENT.md` measures one part of that). A result for such a controller was not prespecified and is not a benchmark result.

### 1.2 What the model leaves out

The model has no flexure or tolerance of printed parts, no servo-to-servo variation within a model, no supply voltage sag under load, no real lighting, and fixed friction for the table (0.8) and the obstacles (0.6) (`docs/SIM2REAL_GAP.md`). The backlash is a reduced-order model (`docs/DESIGN.md` section 12). The contact model is MuJoCo's soft contact with the friction of the register and a grasp that works in it may not work with a printed pad. The camera is a rendered overhead image with intrinsics taken as exact. The scene has one object type (a 30 mm cube) and cylindrical obstacles.

### 1.3 Design status

* The CAD is a scripted reference model (CadQuery). **The Fusion 360 master does not exist**, so the comparison of the generated model with a Fusion mass report (S-01) is untested against real data.
* Twenty-one servo dimensions are provisional until the servos are measured (P-04). The bearings (6806-2RS) are not confirmed obtainable. No print service is chosen, so the print volume, materials and tolerances are assumptions (P-01, P-03).
* **F-03 fails in the worst combined case** (utilisation 1.227, limit 1.0). **F-07 is not met under the servo model**: the pads were below 3 mm above the table in 17.2 % of 1,050 dynamic grasps (`docs/INTEGRATION.md`). **F-05** is open until the real servo travel is measured. These are reported as they are and not waived.
* The fatigue allowable for the printed plates (P-06) assumes a tensile strength of 30 MPa for the printed material. It has not been tested.

### 1.4 Statistics

* The held-out seeds (10000 to 10499) were used once and are spent. A defect found later that changes a result means rerunning the affected cells on the reserve seeds. Both sets stay in the repository (`docs/PROTOCOL.md` section 9).
* The planner clearance and the image thresholds were chosen on development seeds. The held-out result shows no sign of overfitting to them (150 of 150 on development, 500 of 500 held out), but it cannot rule out smaller effects.
* The error analysis and the calibration experiment are **exploratory**: development seeds, 100 episodes per cell (5 failures in 100 has a 95 % interval of 2 to 11 %), no correction for the number of comparisons and the one-at-a-time effects measured at k = 2, beyond the register. One hypothesis (friction drives the grasp failures) was contradicted by these runs and was corrected in `docs/RESULTS.md`.
* The interaction of pairs of assumptions was tested on development seeds (`docs/INTERACTION_EXPERIMENT.md`): the deadband interacts with the camera error and the backlash. The mechanism behind it (dead zones that stop small errors from being corrected) was **not tested** and only six assumptions were paired, so an interaction among the others is not excluded.

### 1.5 What was not done

The grasp-type experiment and the ROS 2 wrapper (optional module) were not done. No hardware was built or tested. No other object, no moving obstacle, no multi-object scene, no learning-based control and no tactile sensing were tried (`docs/REQUIREMENTS.md` section 2).

## Part 2. Safety if the arm is built

* **Electrical.** The servos must never be powered from the ESP32 or a laptop USB port. Each MG996R can draw 2.5 A when stalled (`docs/SERVO_SPECS.md`). Use a regulated supply set to 6.0 V on a multimeter before connecting any servo, with a fuse or current limit, a common ground with the controller and wiring of a gauge suited to the current. A stalled servo heats quickly, do not hold a stall for more than a few seconds during torque tests.
* **Mechanical.** The arm weighs 528.3 g (`docs/ARM_MASS_PROPERTIES.md`) and the shoulder pair can pinch a finger. Clamp the base, keep the workspace clear and test with the power on a switch within reach. A printed link can fail without warning (fatigue, layer separation): keep a hand and the face out of the plane of the arm during the first moves.
* **Software.** The first moves should use the speed and torque limits of the servo model, slow and a test that commands a pose cannot exceed the joint limits (110 degrees window per joint). The simulation does not model a collision with a person.
* **Printing.** Printers and heated filament give off fumes and ultrafine particles. A print service takes that risk, a home printer needs ventilation.

## Part 3. Ethics, law and responsible use

* **Honest reporting.** All 15 cells are reported whatever the result, the held-out run was done once with the code, parameters and cell definitions frozen before it, unmet requirements are marked as unmet and a hypothesis that the data contradicted was corrected in the open. Documents that quote results are checked against the generated tables.
* **People in the loop.** The system has no human-subject data and no personal data: the camera sees a table with a cube and obstacles. A real deployment with a camera in a space where people work would capture images of people. Data protection law then applies (for example the EU GDPR or Uganda's Data Protection and Privacy Act 2019, check the law that applies to the place of use) and the images should not be stored or sent off the device unless needed.
* **Use by industry or government.** This is a hobby-scale arm with no safety function and no certification. A product that works near people or in a factory would fall under machinery and robot safety standards (for example ISO 10218 for industrial robots and ISO 13849-1 for the safety-related parts of control systems. The applicable set depends on the use and the country), which require a risk assessment, safe stopping and force limiting that this design does not have. Do not present simulation success rates as reliability or safety evidence to a customer or an authority. A small pick-and-place arm is a low-risk device and the author is still responsible for describing what it can and cannot do correctly.
* **Licensing and provenance (L-01, L-02).** Code and documents are under PolyForm Noncommercial 1.0.0 and the CAD and STL files under CC BY-NC 4.0 (`LICENSE`, `LICENSE-CAD.md`). Commercial use needs a separate licence from the author. The arm was designed from scratch and as the author states, uses no employer design or data. Third-party dimensions come from public datasheets and product pages, with sources recorded in `cad/` and `docs/CAD_SPEC.md`, several of them conflicting or unreadable and therefore marked provisional. The licence does not cover the servo, bearing or electronics makers' own designs.
* **Environment.** Printed PLA or PETG parts and the servos become waste if the design is discarded. The first order should be small (the coupon first), the arm designed so that servos can be reused and a failed print recycled where the service allows. The 7,500 held-out episodes took 98 minutes on two cores. The development runs were of the same order each, so the compute used is small, but I did not total it.
* **Claims in applications.** Describe the work as a simulation study with an unbuilt design. Do not describe it as a validated robot, a product or a result on hardware.