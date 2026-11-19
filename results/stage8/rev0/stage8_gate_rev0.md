# Stage 8 gate: FEA and engineering verification

**Gate type: HUMAN (sign-off of boundary conditions, mesh and results).** Status: **awaiting review** (2026-11-04).
All numbers come from `results/stage8/` (SolidWorks Simulation 2026, linear static, solid tetrahedral mesh) and from
the hand calculations in `calculations/structures.py`. These are analysis results for the CAD design. No part has been
built or tested. Decisions D-108 – D-111. The results below are from the rerun after finding F1 was applied (D-111: the
CAD's 6061 parts are now 6061-T6).

## Plan items (docs/PROJECT_PLAN.md, Stage 8)

| Item | Delivered | Evidence |
|---|---|---|
| Scripted static study: chassis (mass × dynamic factor at the wheel reactions) | Tub, lid, mast and bearing housings from the CAD, fixed at the four bearing seats; LC1 and LC2 | `results/stage8/fea_chassis.json` |
| Scripted static study: mast (camera mass + acceleration and braking) | Inside the chassis model (the mast stands on the flexible lid), with a read-out section for beam theory | same |
| Scripted static study: motor mounts (reaction torque) | Bearing housing: overhung-shaft bearing and gearbox loads + 24 N·m stall reaction (LC3) | `results/stage8/fea_housing.json` |
| Python hand calculations cross-check each study | Load cases, mast cantilever, shaft and housing, tub beam and wall bound | `results/stage8/hand_calcs.json` |
| Mesh convergence on the critical study | Chassis LC1 at 8, 6 and 4.5 mm; motor mount at 3, 2 and 1.4 mm | both FEA files |
| Iterate the CAD if needed (via YAML) | F1 applied at your decision (6061-O → 6061-T6 in the build scripts; full rebuild, colcon tests 41/41, FEA rerun). F2–F4 are open for your decision | D-110, D-111, `results/stage8/rebuild_all_f1.txt` |

## Toolchain check

Before any rover study, the scripted chain was run on a 300 × 20 × 10 mm cantilever split into two bonded halves
(`cad/scripts/fea_smoke.py` → `results/stage8/fea_smoke.json`). It was checked with three loads: an end force, a 100 g
acceleration, and a remote load 0.1 m beyond the end (force plus moment).

- **Tip deflection:** within 0.1 % of beam theory for all three loads (ratios 1.0010, 1.0007, 1.0006).
- **Mid-span stress:** within 0.1 % (ratios 1.0005, 0.9991, 1.0006).
- **Reactions:** 100 N, 158.9 N and 100 N, each equal to the applied load.
- **Peak at the fixed face:** 17–18 % above beam theory. This is a local peak at the fixture, a singularity rather than a
  real stress.

## Load cases (D-109)

The design mass is **39.83 kg**: the CAD's 28.83 kg plus 11 kg of spare payload on the deck. These inputs are
requirements: the 40 mm step, the 0.4 m/s inspection speed, the 15 kg payload capacity. All other values in YAML
`fea:` are engineering assumptions.

| Case | Load | Used for |
|---|---|---|
| LC1 | Vertical n_z = **4.19 g** with horizontal 0.70 g forward (tyre-limited braking), together | Chassis, mast |
| LC2 | Vertical n_z = 4.19 g with horizontal 0.50 g sideways (skid), together | Chassis, mast |
| LC3 | LC1 wheel load 408.9 N on the overhung shaft (bearing 1595.7 N, gearbox output 1186.8 N), plus the stall reaction 24 N·m | Motor mount |

How n_z is derived:

- A wheel pair rolls down the 40 mm step at 0.4 m/s. At that speed the wheel stays on the edge (below the 0.77 m/s
  limit) and lands at 0.32 m/s.
- It lands on the 40 kN/m tyre with the effective mass of the robot pitching about the other axle's contact points,
  20.8 kg per front wheel. That gives 383 N peak against 91.6 N static, a factor of 4.19.

Sensitivity:

| Variation | n_z |
|---|---|
| Free-rolling pivot | 3.52 |
| Effective mass × 1.5 | 4.90 |
| Step-down at 1.0 m/s (wheel leaves the edge) | 9.82: misuse case, not designed for |

**The design therefore assumes steps are crossed at inspection speed or slower.**

**Acceptance criterion:** factor of safety ≥ 1.5 on yield, using the as-welded allowable at welds:
- 5052-H32: 195 MPa parent, 65 MPa welded.
- 6061-T6: 275 MPa parent, 103 MPa welded (ADM 2020, Table A.3.5; confirm against the design code chosen for
  manufacture).

## Boundary conditions (for sign-off)

**Chassis model** (`cad/fea/chassis_fea.SLDPRT`):
- **Bodies:** tub, lid, mast flange, mast tube (root and upper) and four bearing housings, all touching bodies bonded.
- **Fixtures:** the four bearing seats (housing bores).
- **Acceleration field:** on all bodies.
- **Remote masses** (mass × acceleration at the CG):
  - pan/tilt head, 3.38 kg, rigidly on the mast top;
  - payload plus deck kit, 12.06 kg, distributed over the deck;
  - interior plus tub fittings, 6.99 kg, distributed over the floor;
  - four motor tails, 0.6 kg each, on the floor.
- **Not modelled:** wheel, hub, shaft and the flange half of each gearmotor. They reach the ground through the bearing
  seat itself.
- **Equilibrium:** in every run the reactions equal mass × acceleration (LC1: 215.4 N forward, 1288.4 N vertical;
  LC2: 153.9 N sideways).

**Simplifications:**
- **Bonded joints:** the lid-to-rim and mast-flange-to-lid joints are bonded, stiffer than the real bolted flanges.
- **Solver material:** one material (5052-H32) for every body. The 6061-T6 parts differ by under 1.5 % in E, ν and
  density, and each body's stress is checked against its own material.
- **Panels not modelled:** the access panel and doubler, which stiffen the lid, are absent. That is conservative.

**Motor-mount model** (`cad/fea/housing_fea.SLDPRT`):
- **Fixture:** the flange face that bears on the tub wall.
- **Bearing load:** uniform over the bore.
- **Gearbox reaction:** on the boss end face.
- **Stall torque:** about the axle.
- **Equilibrium:** the net reaction is 408.9 N, which is the design wheel load.

## Results

### Chassis, 4.5 mm mesh (647 k nodes)

| Location | LC1 | LC2 | Factor of safety | Mesh trend (LC1: 8 → 6 → 4.5 mm) |
|---|---|---|---|---|
| Tub welded seams (box corner lines) | 31.9 MPa | 33.0 MPa | **2.04 / 1.97** welded | 27.8 → 31.0 → 31.9: converged (2.8 %) |
| Tub peak, at the sharp battery-hatch corners | 57.6 MPa | 58.9 MPa | 3.38 / 3.31 parent | 42.7 → 49.2 → 57.6: **singular** |
| Lid | 70.4 MPa | 63.6 MPa | **2.77 / 3.06** | 65.6 → 65.4 → 70.4: 7.7 %, not converged |
| Mast read-out section, 100 mm above the weld | 5.08 MPa | 3.46 MPa | — | 5.07 → 5.06 → 5.08: converged (0.4 %) |
| Mast tube root (incl. the bonded corner) | 22.4 MPa | 21.7 MPa | **4.59 / 4.75** welded 6061-T6 | 21.6 → 22.2 → 22.4 |
| Mast flange, at the tube-flange-lid corner | 56.5 MPa | 45.5 MPa | **1.82 / 2.26** welded 6061-T6 | 25.9 → 43.1 → 56.5: **singular** |
| Bearing housings (in the chassis model) | ≤ 11.6 MPa | ≤ 11.7 MPa | ≥ 23 on 6061-T6 | — |
| Mast-top displacement | 9.76 mm | 5.02 mm | — | 9.51 → 9.66 → 9.76: converged (1.0 %) |

### Motor mount, LC3

| Location | 1.4 mm mesh | Factor of safety | Mesh trend (3 → 2 → 1.4 mm) |
|---|---|---|---|
| Bore | 10.5 MPa | — | 10.57 → 10.52 → 10.50: converged |
| Peak, at the boss-to-flange corner | 12.1 MPa | **22.8** on 6061-T6 (machined, not welded) | Grows at the finest mesh: singular |

### Hand calculations versus FEA

| Item | Hand | FEA | Comment |
|---|---|---|---|
| Mast read-out section, LC1 / LC2 | 4.47 / 3.34 MPa | 5.08 / 3.46 MPa | FEA +13.6 % / +3.6 %, on the safe side. The LC1 difference is converged but not explained; the section moment is statically determinate. |
| Mast root at the weld toe, LC1 | 5.2 MPa | 22.4 MPa (peak in the bonded root corner) | The FEA peak is a corner singularity; the converged section agrees with beam theory (row above). |
| Mast-top deflection, LC1 | 0.33 mm (horizontal, rigid base) | 9.76 mm (resultant) | The FEA includes lid rotation and the chassis' vertical deflection under 4.19 g, so the two aren't comparable. The lid governs the mast's stiffness (finding F4). |
| Tub global bending | 0.65 MPa | — | Global bending of the tub is negligible. |
| Tub side wall at the housing | 280 MPa upper bound (strip estimate) | Seams 33 MPa, peak 59 MPa | The bound ignores the floor and the boss; the FEA resolves it. |
| Motor-mount flange | 24.1 MPa upper bound; boss 3.6 MPa bending + 2.1 MPa torsion | 10.5 MPa converged, 12.1 MPa corner | FEA lies between the boss nominal and the flange bound. |

### Hand-calculation-only items

- **Drive shaft (Ø15 plain carbon steel):** von Mises 96.6 MPa in LC3, a factor of safety of 2.28. In normal running
  the rotating bending stress is 17.5 MPa.
- **6202 bearing:** 1596 N peak against a 3750 N static rating.
- **Gearbox output:** carries a radial load of 1187 N peak, 284 N static (finding F2).

## Verdict for review

- **Criterion met:** with F1 applied, every result meets the 1.5 criterion. The lowest values:

  | Location | Factor of safety | Basis |
  |---|---|---|
  | Mast-flange corner | 1.82 | Welded 6061-T6; singular corner, so an upper bound on the computed peak |
  | Tub seams | 1.97 | Welded 5052-H32, LC2 |
  | Lid | 2.77 | — |
  | Motor mount | 22.8 | — |

- **Before F1:** the mast flange was at 0.98, against the CAD's former annealed material.
- **Peaks that grow with refinement:** these are sharp-corner singularities, not converged stresses:
  - the tub's hatch corners;
  - the mast tube-flange-lid corner;
  - the housing's boss-flange corner.

  Real parts have corner radii and fillet welds, which have to be specified (F3).
- **Lid:** its peak changed 7.7 % on the last refinement, just outside the 5 % tolerance, with a factor of safety of
  2.8.

## Findings for your decision (D-110, D-111)

1. **F1, material: applied (D-111).** The CAD's 6061 parts are now 6061-T6 instead of annealed 6061-O. Mass, CG,
   inertia, URDF and tests are unchanged.
2. **F2, gearbox load: open.** The overhung wheel puts 2.9× the wheel load on the gearbox output. Either specify the
   radial rating (≥ 1.2 kN peak at about 10 mm from the flange) at gearmotor selection, or add a second shaft bearing.
3. **F3, hatch corners: open.** The battery-hatch cut-out needs a specified corner radius.
4. **F4, mast stiffness: open.** The mast top moves 9.8 mm under LC1, mostly from the 3 mm lid flexing. That matters
   for camera stability, not strength. A frequency study or a mast-base doubler would quantify or fix it.

## Not covered

- **Fatigue:** no fatigue assessment.
- **Bolts:** no bolt or weld-throat sizing.
- **Buckling:** no buckling check of the 2.5 mm walls.
- **Dynamics:** no dynamic or drop analysis. Impact is treated quasi-statically through n_z.
- **Thermal:** no thermal loads.
- **Mesh:** the 2–3 mm walls are meshed with solid tetrahedra at 4.5 mm global size; a shell model wasn't used.

## Review checklist

1. Boundary conditions: the fixtures at the bearing seats, the bonded joints, and the remote masses and their seats.
2. Load cases and the n_z derivation, including the speed limit for steps.
3. Mesh trend table, and the singular corners treated as such.
4. Findings F2–F4: which ones to apply in the CAD (via YAML, then a rebuild and rerun). F1 is applied (D-111).
