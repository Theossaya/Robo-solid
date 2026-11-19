# Stage 8 gate: FEA and engineering verification

**Gate type: HUMAN.** Status: **APPROVED 2026-11-19** (human review of revision rev2 with the D-117 requirements).

**Approval record:** approved by the user on 2026-11-19 with the proposed verdict, PASS with the recorded open requirements: F2 gearmotor rating at selection; shaft steel certificate (yield ≥ 234 MPa); tyre radial stiffness ≤ 49 kN/m; steps crossed at ≤ 0.4 m/s; weld sizing and WPS; bonded-doubler qualification; peaks at bonded contact edges and weld corners not resolved by this mesh. All results are analysis and simulation results; nothing has been built or tested physically.

All numbers come from `results/stage8/` (SolidWorks Simulation 2026, linear static, solid tetrahedral mesh) and from
the hand calculations in `calculations/structures.py`. Derived values (before/after, stiffness, camera,
reconciliation, convergence) come from `calculations/stage8_post.py` → `results/stage8/summary.json`. These are analysis
results for the CAD design. No part has been built or tested.

**Revisions:**
- **rev0:** the original Stage 8 design with F1 (6061-T6), recorded in `results/stage8/rev0/`. Its gate document is
  kept as `results/stage8/rev0/stage8_gate_rev0.md`.
- **rev1:** after F3 and F4 (D-113, D-114). Its inputs are archived in `results/stage8/rev1/`; its results are the
  `*_rev1_*` files and `fea_housing.json`.
- **rev2:** after your decisions of 2026-11-13 (D-116). It is the revision under review. Its results are the
  `*_rev2*` files.

Decisions: D-108 – D-111 (rev0), D-112 (F2, step speed, tyre sensitivity), D-113 (F3), D-114 (F4), D-115
(integration regression), D-116 (rev2) and D-117 (drive conditions as requirements).

## What changed

| Rev | Item | Change | Where |
|---|---|---|---|
| rev1 | F3 hatch | R10 internal corners on the battery-hatch cut-out | YAML `packaging.battery_hatch_corner_radius`, `build_chassis.py` |
| rev1 | F3 housing | R1 boss-to-flange fillet; 1.2 mm × 45° chamfer on the tub bore edge, so the fillet seats | `bearing_housing.boss_fillet_radius`, `bearing_bore_chamfer` |
| rev1 | F3 mast weld | Tube slip-fitted in the flange bore (0.2 mm radial root gap), 3 mm fillet weld all round on top | `mast_tube.weld_leg`, `flange_bore_gap`, `build_mast.py` |
| rev1 | F4 doubler | 4 mm 5052-H32 plate under the lid at the mast base (210 × 330 mm, R10 corners), clamped by the mast-flange bolts | `packaging.mast_doubler` |
| rev1 | F2 | Gearmotor selection requirement (no hardware change) | `fea.gearmotor_requirement`, `hand_calcs.json` → `gearmotor` |
| rev1 | Step speed | `requirements.step_crossing_max_speed` 0.4 m/s (R) | YAML, `docs/requirements.md` |
| rev1 | Camera criterion | `fea.camera_stability` (A) | YAML |
| **rev2** | **6202 moved outboard** | Bearing centre 2 mm inside the wall's outer face (was 9.5 mm). The span between the shaft supports goes from 20.5 to **28 mm**; 2.5 mm of the 6 mm flange stays outboard as a retaining-ring land. Envelope unchanged | `packaging.bearing_seat_offset`, `build_drive.py`, `structures.py` |
| **rev2** | **Shaft steel spec** | Drive-shaft steel yield ≥ **234 MPa** (R, procurement). The CAD keeps "Plain Carbon Steel" (220.6 MPa) as a conservative placeholder | `fea.shaft_steel_min_yield_mpa` |
| **rev2** | **A1 lid opening** | R10 internal corners on the lid's access-panel opening, and on the gasket and doubler frame inner edges | `access_panel.opening_corner_radius`, `build_chassis.py` |
| rev1–2 | Tooling | `export_urdf_links.py` closes each part window (the export hung with 36 parts open); `run_unit_tests.sh` and `run_full_mission.sh` take output-path overrides so earlier stage records stay untouched | D-114, D-115 |

**Preserved:**
- F1: 6061-T6 on all 6061 parts.
- The approved Stage 7 configuration: navigation, mission and controller parameters are unchanged (your decision of
  2026-11-13 on the step speed).
- The acceptance criteria: FOS ≥ 1.5 on yield (welded allowables at welds) and ≤ 5 % mesh convergence.

## Method

**Chassis model:**
- Bodies: tub, lid, mast (flange, weld, tube segments), doubler and four bearing housings, all bonded.
- Fixtures: the four bearing bores.
- Loads: the acceleration field, plus remote masses at their CGs (head 3.38 kg rigid on the mast top, payload
  12.06 kg on the deck, interior 6.99 kg on the floor, motor tails 4 × 0.6 kg).
- Load cases (D-109):
  - LC1: 4.19 g down plus 0.7 g forward.
  - LC2: 4.19 g down plus 0.5 g sideways.
  - G1: 1 g.
  - KX and KY: 100 N on the head. These are stiffness probes, not design loads.
- Mesh: 4.5 mm global (LC1, LC2) and 6 mm (G1, KX, KY). For convergence, LC1 is rerun with local controls of 3 and
  2 mm on the mast base, the hatch and the lid (756 k → 834 k → 878 k nodes in rev2).

**Motor-mount model:**
- One bearing housing on a 5052 wall patch, fixed at the patch rim, so the support sits away from the fillet.
- The bearing load is spread over the whole bore.
- LC3 at 3, 2, 1.4 and 1 mm.

**What rev2 reran:**
- LC1 with its refinement sweep, LC2, and LC3 (`fea_chassis_rev2_*.json`, `fea_housing_rev2.json`).
- **Carried over from rev1:** KX, KY, G1 and the camera estimate. Neither rev2 change touches the mast load path:
  LC1 mast-top pitch is 0.2335° in rev2 vs 0.2338° in rev1.

**How runs were made:**
- One case per call through the `run_sw.ps1` watchdog (`results/stage8/fea_chain_rev1b.txt`,
  `results/stage8/chain_rev2.txt`).
- The first rev2 LC2 attempt was stopped by a critical-battery sleep (06:35–09:30, laptop off AC) and was rerun.

**Read-outs:**
- Per-body and per-face maxima.
- Tub seam lines.
- The mast section 100 mm above the weld.
- Hot-spot rings at 0.4 t and 1.0 t above the weld toe.
- Displacements at probe points.
- Seat reactions.

## Results against the acceptance criteria

### Strength (FOS ≥ 1.5)

Only converged values (or hand calculations) are used as verified factors of safety. Peaks that grow with refinement
are listed separately with their highest reading, and are not claimed.

**Converged or hand-calculated (LC1 unless noted):**

| Location | rev0 | rev1 | rev2 (mesh trend) | Allowable | FOS rev2 | Status |
|---|---|---|---|---|---|---|
| Battery-hatch corner | 57.6 MPa, singular | 46.2 (R10) | 45.2 → 47.8 → 46.2 (3.4 %) | 195 parent 5052 | **4.2** | Pass, converged |
| Lid A1 opening corner fillet (new R10) | 70.4 lid peak | 32.3 at the sharp corner, singular | 20.3 → 20.7 → 20.2 (2.4 %) | 195 | **9.7** | Pass, converged |
| Lid peak (whole body) | 70.4 | 32.3, singular | 21.4 → 21.8 → 20.6 (−5.4 %, falling) | 195 | 8.9 on the highest reading | Pass. No longer grows; the last step is just outside 5 % |
| Mast read-out section (100 mm above the weld) | 5.08 | 4.97 | 4.97 → 4.97 → 4.97 | 103 welded 6061-T6 | 20.7 | Pass, converged |
| Mast doubler | — | 25.2 | 17.1 → 24.1 → 25.0 (3.6 %) | 195 | 7.8 | Pass, converged; bonded-face caveat |
| Housing boss surface at the fillet tangent (LC3) | 12.1 sharp corner, singular | 15.0 → 14.8 → 15.1 | 9.9 → 9.7 → 10.0 at 2 / 1.4 / 1 mm (3.1 %) | 275 6061-T6 | **27** | Pass, converged (lower: bearing load 1625 → 1190 N) |
| Mast fillet weld, nominal throat (hand) | — | 4.1 MPa | 4.1 MPa (unchanged) | 79 (4043 filler shear, A) | 19.3 | Pass, nominal only |
| Drive shaft, LC2 (hand) | — | 155.6 MPa: FOS 1.42 on 220.6 | 145.0 MPa | **234 specified** (220.6 placeholder) | **1.61** (1.52 on the placeholder) | **Pass** (was FAIL) |
| 6202 static safety s0, LC2 (hand) | — | 2986 N: s0 1.26 | 2186 N vs C0 3750 N | s0 ≥ 1.5 (usual) | **1.72** | **Pass** (was FAIL) |
| Drive shaft / s0, LC1 and LC3 (hand) | 2.28 (LC3) | 2.07 / 2.00 | 98.1 MPa / 1373 N | — | 2.39 / 2.73 | Pass |

LC2 in rev2 (`fea_chassis_rev2_lc2.json`) follows the same pattern: hatch fillet 46.6 MPa, lid 18.1, doubler 15.3,
mast flange 20.3, seams 28.2. The stresses that don't depend on the lid opening match rev1 within 1 %.

**Still growing with refinement (singular or contact-edge artefacts; no factor of safety claimed):**

| Location | rev0 LC1 | rev2 LC1, controls none / 3 / 2 mm | Why it grows |
|---|---|---|---|
| Mast flange underside, edge of the bonded contact with the lid/doubler | 56.5 | 23.4 / 24.8 / 30.9 | Edge of a bonded contact; the real joint is bolted |
| Mast weld body | — | 15.6 / 17.5 / 18.9 (8.1 %) | Re-entrant root and toe corners of the weld section |
| IIW hot spot at the weld toe (SY) | — | 6.6 / 12.2 / 16.8 | **Not valid at this mesh:** the 0.4 t ring is 0.8 mm from the toe, inside 2 mm elements |
| Tub seam lines (welded, 65 MPa) | 31.9 | 27.0 / 27.0 / 29.4 (8.9 %) | Sharp internal corners: the seam welds aren't modelled |
| Housing flange/wall-patch contact face (LC3) | — | 11.3 / 15.2 / 18.0 / 19.6 at 3 / 2 / 1.4 / 1 mm | Bonded contact edge |

**Remaining growing peaks:** after rev2, every growing peak sits at a bonded contact edge or an unmodelled weld
corner. The lid's sharp-corner singularity from rev1 is gone. Even the highest readings are below the allowables, but
they depend on the mesh, so they don't show a verified FOS.

**Limitation:** the scripts report per-face maxima. No stress was read at a fixed distance from these points.

### Mesh convergence (≤ 5 %)

| Monitored result (rev2 LC1, local controls 3 → 2 mm) | Change | Status |
|---|---|---|
| Mast section | 0.0 % | Converged |
| Mast-top pitch | 0.2 % | Converged |
| Hatch fillet | 3.4 % | Converged |
| Lid opening corner fillet | 2.4 % | Converged |
| Lid peak (whole body) | 5.4 %, falling | Just outside the tolerance; not growing |
| Doubler | 3.6 % | Converged |
| Housing boss surface (1.4 → 1 mm) | 3.1 % | Converged |
| Mast flange, weld body, hot spot, tub seams | 8–38 % | Not converged (contact edges and weld corners, table above) |

### Stiffness and camera stability (F4)

The 9.76 mm in rev0 was the largest **resultant displacement**, mostly translation of the mast top caused by the lid
rotating under the flange under the 4.19 g landing case. It is not camera pointing error. Pointing error is the head's
**rotation**.

| LC1 (relative to the tub unless noted) | rev0 | rev1 | rev2 |
|---|---|---|---|
| Mast top x (forward) | 9.50 mm | 2.37 mm | 2.36 mm |
| Mast top z | −1.81 mm | −0.46 mm | −0.46 mm |
| Head pitch | 0.889° | 0.234° | 0.233° |
|  of which mast-base (lid) rotation | 0.851° | 0.195° | — |
|  of which tube bending | 0.038° | 0.039° | — |
| Tub rotation (whole chassis) | 0.0001° | < 0.0001° | < 0.0001° |
| Max resultant displacement | 9.76 mm | 2.43 mm | 2.43 mm |
| LC2 head roll / pitch | 0.269° / 0.360° | 0.068° / 0.103° | 0.068° / 0.103° |
| G1 (1 g) top x / pitch | 0.92 mm / 0.085° | 0.27 mm / 0.024° | (rev1) |
| Head stiffness KX / KY | 4430 / 7101 N/m | 19 842 / 31 526 N/m | (rev1) |
| First-mode estimate, pitch / roll (from stiffness, m_eff 3.49 kg) | 5.7 / 7.2 Hz | 12.0 / 15.1 Hz | (rev1) |

**Camera criterion (A, D-114):**
- The criterion: residual head rotation at image capture ≤ 1 px of the RGB camera (70° / 640 px = 0.109°), after a
  normal 1 m/s² stop and the aim server's 0.5 s settle.
- Damping ratio 0.02–0.05, assumed (not measured).
- The robot is stationary when it captures. The 4.19 g landing case is a transient while driving and is not a
  capture condition.

| Residual at capture, ζ 0.02 | Pitch | Roll | Meets |
|---|---|---|---|
| rev0 | 0.051° | 0.031° | Yes |
| rev1 (= rev2) | 0.008° | 0.005° | Yes |

**Notes:**
- Both designs meet the criterion. The doubler mainly moves the mast modes above the robot's rigid-body modes on its
  tyres (7.6 Hz pitch, 9.4 Hz roll, 10.0 Hz bounce); in rev0 they sat close to them.
- **Frequency check:** a frequency study isn't licensed here (error 22). The estimate is single-mode with the seats
  fixed and leaves out the tyre modes. A modal study, or a ring-down test on hardware, would replace it.

**Bonded-joint qualification (open):**
- The FEA bonds the doubler over its whole face. That is fully composite, and raises the local lid bending stiffness
  12.7× (`summary.json` → `bonded_doubler`).
- A plate clamped only by the flange bolts, slipping freely, would give 3.4×.
- The real stiffness lies between these two bounds until a bolted-contact model or a stiffness test qualifies it.
- The camera criterion holds anywhere in that range, because rev0 (no doubler) already passes.

### Load-path checks

**13.6 % mast read-out difference (rev0):** investigated with the same component and location, and no tuning.
- The +13.6 % compared FEA von Mises with the hand axial-plus-bending value. von Mises at that section is 1.053 × |SY|.
- Comparing the compressive fibre SY directly: FEA −4.83 vs hand −4.47 MPa (+8 %).
- Under pure head moments the FEA matches beam theory: KX 1.023, KY 1.001 (rev1: 1.006, 1.000).
- The remaining +8 % matches a non-uniform axial stress under vertical load, measured in G1 (±0.093 MPa per g; × n_z
  = 0.39 MPa). LC2 shows the same (−3.62 vs −3.34).
- Bending ratio LC1: rev1 1.084, rev2 1.083.
- **The cause of that non-uniformity is not identified.** Candidates are the bonded segment interfaces or load
  eccentricity. The difference is on the safe side.

**Bearing-seat reactions vs wheel loads (rev2):**
- The seat reactions add up to the design load: ΣFz 1318.5 N (LC1) and 1318.6 N (LC2) = model mass × n_z g.
- Per seat, FEA plus unsprung mass vs the hand wheel load: 0.87–1.16 (LC1) and 0.92–1.09 (LC2).
- Fore-aft load transfer: 11.7 N per wheel in the FEA (rev1) vs 87.1 N by hand.
- Reason: the FEA fixes the bores. The braking force is reacted at axle height rather than at the ground, and the
  clamped bores carry moments.
- **The hand per-wheel loads remain the design loads** for the wheel, shaft, bearing and gearmotor.

**Tyre-stiffness sensitivity** (40 kN/m is an assumption):

| Tyre stiffness | n_z |
|---|---|
| 20 kN/m | 3.25 |
| 40 kN/m | 4.19 |
| 60 kN/m | 4.90 |
| 80 kN/m | 5.51 |

**Effect on the results:**
- **Structure:** stresses scale with n_z, so at 60 kN/m (+17 %) every converged structural FOS above stays ≥ 3.5.
- **Drive (computed, `hand_calcs.json` → `sensitivity.tyre_stiffness_drive_lc2` and `drive_lc2_limits`):** the LC2
  shaft and 6202 are the small margins.

  | Tyre stiffness | 20 kN/m | **40 kN/m (design)** | 60 kN/m | 80 kN/m |
  |---|---|---|---|---|
  | Shaft FOS (specified steel, 234 MPa) | 2.01 | **1.61** | 1.40 | 1.26 |
  | 6202 static safety s0 | 2.14 | **1.72** | 1.49 | 1.34 |

- **The drive checks pass only for a tyre radial stiffness ≤ 49.6 kN/m** (shaft) and ≤ 58.9 kN/m (bearing). The YAML
  gives 20–80 kN/m as the typical range for this class of semi-pneumatic tyre.
- **Requirement (D-117, your decision 2026-11-14):** `requirements.tyre_radial_stiffness_max` = **49 kN/m** (R). At
  49 kN/m the shaft is at 1.51 and s0 at 1.60 (`hand_calcs.json` → `drive_conditions`). The 40 kN/m design assumption
  (A) sits inside it.

### F2: gearmotor requirement (closes as a requirement, your decision 2026-11-13)

rev2 values, from `hand_calcs.json` → `gearmotor.requirement`:

| Requirement (margin 1.5 included) | rev1 | **rev2** |
|---|---|---|
| Peak radial load at the output, 10 mm inside the mounting face | 3773 N (37.7 N·m at the face) | **2573 N (25.7 N·m at the face)** |
| Peak axial load | 353 N | 353 N |
| Peak output torque | 24 N·m | 24 N·m |
| Continuous radial load and life | 310.7 N for 2500 h at 38.2 rpm | **198.8 N** for 2500 h at 38.2 rpm |
| Sensitivity of the LC2 peak radial to the support position (5 / 10 / 20 mm), before margin | 3327 / 2515 / 1691 N | 2088 / 1715 / 1264 N |

**Status:** F2 is closed for this simulation project as a recorded procurement requirement. It is **not** a
structural verification: no gearmotor is selected. It is verified only when a selected gearmotor's datasheet rating
covers this load point, load type and speed. Moving the bearing outboard cut the requirement by a third.

### Step-crossing speed (kept nominal, your decision 2026-11-13)

`step_crossing_max_speed` = 0.4 m/s is an explicit operating requirement (R), and n_z = 4.19 depends on it.

**Navigation enforces it only nominally:**
- Regulated Pure Pursuit tracks 0.4 m/s.
- The velocity smoother allows 0.5 m/s, teleop 1.0 m/s.
- There is no step detection.

At the 0.5 m/s smoother cap the wheel still stays on the edge (limit 0.77 m/s), but it lands at 0.40 m/s and
**n_z = 4.98**, 19 % above 4.19 (`hand_calcs.json` → `step_crossing.nav_smoother_cap`). The approved Stage 7
configuration was not changed. At that cap the drive checks fall below the criterion: shaft 1.38, s0 1.47
(`step_crossing.nav_smoother_cap`). **This is a stated limitation:** steps must be crossed at ≤ 0.4 m/s under Nav2 path
tracking, not in teleop or at the smoother cap.

### Weld sizing

Weld sizing stays **an open manufacturing requirement**:
- **Mast weld:** 3 mm fillet weld in the CAD; the nominal throat check passes (FOS 19.3, filler strength assumed).
  The toe stress is not resolved.
- **Tub seams:** not sized.
- **Procedures:** no weld procedure specification (WPS), and no design code chosen.

### CAD, mass and model consistency

**rev1:**
- Rebuild: every part passes `check_part`; the audit passes, including six F4 and two F3 checks
  (`results/stage8/rebuild_all_rev1.txt`).
- Mass +0.732 kg: `base_link` 19.143 → 19.875 kg; empty CG x −18.2 → −21.9 mm (limit 30); design mass 39.83 →
  40.56 kg (`results/stage8/mass_change_rev1.json`). Longitudinal static tip margin (empty) 28.8 → 28.1°.
- colcon tests 41/41 (`results/stage8/unit_tests_rev1.json`).

**rev2:**
- Rebuild clean; the audit passes all 36 checks, including three new D-116 checks: retaining-ring land 2.5 mm
  (≥ 2), bearing inside the housing (12.5 mm to the boss end), opening radius within the panel overlap
  (`results/stage8/rebuild_all_rev2.txt`, `cad/exports/audit_report.md`).
- The corner fillets are confirmed by mass: lid +0.7 g, as expected for four R10 corners in 3 mm plate.
- `base_link` +1.6 g, CoM shift < 0.01 mm, inertia change < 0.25 % (`results/stage8/mass_change_rev2.json`).
- colcon tests 41/41, including YAML ↔ xacro ↔ `mass_properties.json` / `urdf_links.json` consistency
  (`results/stage8/unit_tests_rev2.json`).

**Integration regression with the rev1 mass (D-115, 2026-11-13; `results/stage8/regression/summary.md`):**
- **Drive tests: all 8 gates pass.** 2 m error +0.20 to +0.36 % (Stage 4: +0.31 to +0.37 %); 90° error +0.22 to
  +0.51° (+0.33 to +0.39°); spin ratio 1.000; ramp, uneven and cross-axle results the same as Stage 4 within 0.3 %,
  0.1° and 9 mm lateral.
- **Stop time** after command loss: 0.61–0.65 s vs 0.85–0.89 s in Stage 4. That matches the later
  `cmd_vel_timeout` change (0.5 → 0.25 s), not the mass; this wasn't checked directly.
- **Nominal mission:** 5/5 inspected with the same grades as Stage 7 (area ratios within 0.005), home reached, docked
  with charging. It is one run, so it doesn't re-establish the D-085 docking statistics.
- **Not rerun for rev2:** the rev2 mass change (+1.6 g on `base_link`) is far below anything the simulation
  resolves.

## Proposed verdict

**PASS, with recorded open requirements** (approved 2026-11-19). The two drive conditions are
now requirements (D-117): a tyre radial stiffness ≤ 49 kN/m, and steps crossed at ≤ 0.4 m/s.

- **Structure:** every converged result meets FOS ≥ 1.5 (lowest: hatch fillet 4.2), with margin for any tyre in the
  20–80 kN/m range.
- **Drive:** the shaft (1.61 on the specified steel) and the 6202 (s0 1.72) now pass at the design assumptions.
  These hold within the two requirements (tyre ≤ 49 kN/m, steps at ≤ 0.4 m/s).

  Above either limit, the shaft and bearing fall below 1.5 (at 60 kN/m: 1.40 / 1.49; at the 0.5 m/s smoother cap:
  1.38 / 1.47).
- **Lid:** the sharp corner of the access opening is resolved (fillet converged, FOS 9.7).
- **Camera:** stiffness meets the camera criterion with a wide margin.
- **Integration:** all 8 drive tests pass and the nominal mission completes.
- **Remaining open items (requirements, not analysis failures):**
  - F2 gearmotor rating, to be verified at selection.
  - Shaft steel certificate showing yield ≥ 234 MPa.
  - Weld sizing and WPS.
  - Bonded-doubler qualification.
  - Peaks at bonded contact edges and weld corners that this mesh doesn't resolve.
  - The step-speed limitation (nominal enforcement only), now also a drive condition.
  - The tyre radial stiffness requirement (≤ 49 kN/m, D-117), to verify at tyre selection.

## Points put to the reviewer (settled by the approval)

1. **Drive conditions:** accepted as requirements (D-117).
2. Whether the proposed verdict, a pass with these open requirements, is acceptable for Stage 8.
3. Whether the weld-toe and contact-edge peaks are acceptable as unresolved, or need a sub-model or bolted-contact
   study (hours per case on this machine).
4. Whether one nominal mission is enough regression, or the fault and low-battery missions should be repeated
   (about a day of machine time).

## Not covered

- **Fatigue** and **bolts**: no assessment or sizing.
- **Buckling:** none.
- **Dynamics:** no dynamic, drop or modal analysis (modal not licensed).
- **Thermal:** no thermal loads.
- **Joints:** bonded rather than bolted contact.
- **Mesh:** solid elements on 2–3 mm walls; no shell model.
- **Hot spot:** the weld-toe hot spot needs a sub-model with ≤ 0.8 mm elements.
