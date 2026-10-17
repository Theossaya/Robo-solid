# Stage 3 Closure: Engineering Review Pack

*params v1.1.0 · 2026-10-17. Evidence: `calculations/results/{pantilt_clearance,cross_axle}.json`,
`cad/exports/{audit_report.md,mass_properties.json}`, `colcon test rover_description`.*

Status key: **DONE** = implemented and verified · **PROPOSAL** = waiting for your approval (changes validated geometry) ·
**REPORT** = finding only, nothing changed.

## Update: v1.2.0 decisions applied (2026-10-17)

| Item | Decision | Result |
|---|---|---|
| P-001 pan/tilt clearance | **Approved → done** (D-030) | Swept minimum **14.0 mm** (plate 14.2, arms 14.0, housing 14.5); CAD sweep of 18 poses collision-free |
| P-002 cable route R2 | **Approved → done** (D-031) | Harness modelled (port, 3 clips, Ø16 arm bore, head gland) and included in the CAD sweep: no collisions; **22.2 mm** min to the moving head; gland axial gap 8.0 mm (constant) |
| X-001 cross-axle | **Keep rigid + operating limit** (D-032) | Requirement `cross_axle_limit` = 10 mm. Gazebo diagonal FL+RR plates at 0.4 m/s (2× the limit speed): 20 mm: roll 2.4°, pitch 2.8°, lateral +4 mm, distance −0.49 %; 30 mm: roll 2.1°, pitch 4.1°, lateral −17 mm, distance −0.84 %. Traversed both. *Sim tyres are rigid; real wheel loads follow the analytic model (0 % on the unloaded diagonal)* |
| Service access | Proposals A1 / B0 / C in `docs/service_access_proposals.md` (**waiting for approval**); battery connector, hatch cover and head rear cover **modelled** (D-033) | Audit service table: battery, connector, hatch cover, pan/tilt actuators, camera mounts OK; electronics, gearmotors, LiDAR = open proposals |
| Verification (item 8) | Full regeneration from source | 33/33 parts rebuild cleanly; assembly 28.45 kg; **CAD audit 20/20 PASS**; ROS tests 29, 0 failures (2 intentional Stage 4 xfails) |

## 1. Pan/tilt clearance: PROPOSAL

Swept analysis (0.5° steps over tilt −45…+90°; pan does not change head-to-yoke distances because the head and yoke
pan together):

| Case | Head↔yoke plate | Head↔yoke arms | Head↔pan housing | **Minimum** |
|---|---:|---:|---:|---:|
| As built (with the new lens hoods) | 9.0 mm | 9.0 mm | 14.5 mm | **9.0 mm** |
| C10 edge chamfer only | 14.5 | 9.0 | 14.5 | 9.0 |
| **C10 edge chamfer + yoke width 190 → 200 mm** | **14.5** | **14.0** | **14.5** | **14.0 mm** |

There are two 9 mm minimums, not one: under the head (to the yoke plate) and beside it (to the arms). So the head
chamfer alone doesn't raise the minimum.

**Proposed (small, local):**
- a) 10 mm chamfer on the head's four edges parallel to the tilt axis (swept radius 75.0 → 69.5 mm)
- b) yoke width 190 → 200 mm (each arm moves out 5 mm)

Camera height (1.000 m), pan/tilt ranges, all ROS frames, the head's front face, the sensor positions and the robot
envelope are unchanged.

**Tolerance assessment:**
- Stack: tilt-bore position 0.15, arm height/flatness 0.20, plate thickness 0.25, head housing 0.50, bearing play 0.10,
  head mounting 0.30. Worst-case **1.5 mm**, RSS **0.7 mm**.
- At the proposed 14.0 mm the worst-case minimum is 12.5 mm.
- If you'd rather keep 9 mm, the worst-case minimum is 7.5 mm. That's still positive, but leaves little room for a cable
  or a dented housing.

## 2. Camera-head cable route: PROPOSAL (design verified analytically)

| Route | Min clearance to the moving head (full tilt range) | Verdict |
|---|---:|---|
| R1: over the yoke plate, up the inside of the arm | **1.0 mm** at every tilt (cable squeezed in the 9 mm head/arm gap) | Pinch point, rejected |
| **R2: radial port under the plate, up the outside of the left arm, axial entry** | **17 mm** (22.5 mm with the item-1 proposal) | No pinch points |

**R2 route:**
1. Tub gland under the lid at the mast base. *(gland: DONE)*
2. Up inside the mast tube.
3. Strain relief and clock-spring cable wrap inside the pan stage (±170° is taken as cable wrap, not as bending).
4. Exits through a radial port in the pan stage's rotating ring, just under the yoke plate overhang.
5. Cable guide clip under the plate at the left-arm root.
6. Two clips up the *outside* of the left arm.
7. Service loop of at least 150 mm.
8. Enters along the tilt axis through a Ø16 bore in the left arm into a gland on the head's left face. On the axis, tilt
   only twists the cable (135° over the loop); it never bends or squeezes it.

The tilt actuator goes on the right arm.

**Geometry this needs (hence a proposal):**
- a Ø16 bore in the left yoke arm on the tilt axis
- a radial port and a rotating top ring in the pan housing envelope
- cable-guide clips, plus cable bodies added to the CAD sweep

## 3. Service access: REPORT (nothing changed)

See the "Service access" table in `cad/exports/audit_report.md`. Issues:
- **Electronics enclosure:** only reachable by lifting the lid, which carries the mast and pan/tilt head, the LiDAR and
  its guard. *Options:* a hinged or bolted access panel in the lid between the mast flange and the LiDAR; or a slide-out
  electronics tray through the right wall, which is free of the battery hatch.
- **Gearmotors:** they can't be withdrawn axially (10 mm left/right tip gap < 20 mm shaft engagement). The working
  sequence is wheel → hub → withdraw shaft outward → unbolt flange → lift out, with the lid off. *Option:* a
  quick-release coupling on the shaft, so the motor comes out without disturbing the wheel side.
- **LiDAR cable** passes through the lid, so disconnecting it needs the lid off. *Option:* a lid-mounted bulkhead
  connector.
- **Provisions not yet modelled:** battery connector on the hatch-side face; battery-hatch cover; camera-head rear
  access cover.

## 4–6, 9. Frames, mass-properties export, CAD↔Xacro tests, audit format: DONE
- **Frames:** ten named coordinate systems in `rover.SLDASM` (CSYS_BASE_LINK, 4 wheels, LIDAR, IMU, PAN, TILT, CAMERA).
  All are aligned with ROS axes and match the URDF frames to < 0.5 mm.
- **`cad/exports/mass_properties.json`:** mass, CG, full inertia tensor about the CG in ROS axes, principal moments,
  bounding box, per-component mass/CG, CSYS origins and CAD-measured geometry. It also records parameter version,
  SolidWorks version, timestamp and git commit (with a dirty flag).
- **`test_cad_consistency.py`:** 20 checks. Wheel diameter, positions, wheelbase/track, ground clearance and every
  sensor/joint frame are checked against both the CSYS and the measured CAD bodies. Mass/CG are xfail by design until
  Stage 4 swaps the budget inertials for CAD values.
- **Audit:** measured | requirement | margin, plus a metadata header.

## 7. Rigid-chassis cross-axle: REPORT (D-010 not reopened by me)

Model: rigid chassis on four unilateral tyre springs (40 N/mm, sensitivity 20–80), 45.7 kg design mass.

| Case | FL | FR | RL | RR | Min wheel load |
|---|---:|---:|---:|---:|---:|
| Flat | 100 % | 100 % | 100 % | 100 % | 100 % |
| Single wheel +20 / +30 mm | 200 % | 0 % | 0 % | 200 % | **0 %** |
| Diagonal pair +20 / +30 mm | 200 % | 0 % | 0 % | 200 % | **0 %** |
| CAD empty robot, any of the above | 187 % | 0 % | 12 % | 200 % | **0 %** |

- **Lift-off threshold** (one wheel raised): **11.2 mm** at 40 N/mm (22.4 mm at 20 N/mm, 5.6 mm at 80 N/mm). Every
  20/30 mm case is past it, so the chassis rocks onto one loaded diagonal and tilts 2–3°.
- **What still works:** each side keeps one driven wheel at about 2× nominal load. Straight-line traction per side is
  unchanged, and a point turn needs 105 N per side against about 157 N available. Static stability is maintained.
- **What degrades:** wheel odometry (one wheel per side is slipping or unloaded), diagonal rocking that tilts the LiDAR
  scan plane about 2–3°, and shock loads on the unloaded wheel when it lands.
- **The Stage 2 ±10 mm uneven patch is below the threshold**, which is consistent with its clean results.
- **If you choose to reopen D-010:** elastomer drive-module mounts (a few mm of travel) would *not* fix 20–30 mm warp.
  Keeping ≥ 25 % minimum load at 30 mm diagonal needs ≈ 15 mm travel per wheel at ≤ 5.6 N/mm, which is real
  suspension. The minimal real option is a **pivoting (walking-beam) front axle**, which removes warp loading entirely.
  The alternative is to keep the rigid chassis and add an **operating limitation**: cross diagonal obstacles over
  10 mm slowly and square-on.

## 8. Full regeneration and verification: DONE (for everything approved so far)
Rebuilt from source with `cad/scripts/rebuild_all.ps1` (params v1.1.0):
- 29/29 parts rebuild cleanly; assembly 28.17 kg; 0 static interferences; all 10 CSYS aligned.
- **Audit: 18 PASS, 1 WATCH** (pan/tilt minimum clearance 9.0 mm vs the 12 mm target, which P-001 resolves). Margins:
  length 80 mm, width 60 mm, ground clearance 5 mm, motor-to-floor 1.5 mm over the 3 mm minimum, LiDAR occlusion 8.0°
  (7° under the limit), mass 6.5 kg under budget.
- **ROS tests:** URDF 6/6; CAD↔Xacro 20 pass + 2 xfail (mass/CG until Stage 4); colcon total 29 tests, 0 failures.
- Once P-001/P-002 are decided, the same pipeline is rerun end to end.

## Additions implemented (approved list): DONE
- **Hollow bumpers:** 3 mm ABS walls, 2.48 → 0.44 kg.
- **Rubber impact strips:** along the bumper bottom edges, below the ultrasonics.
- **Mushroom E-stop:** on the rear wall beside the rear handle, inside the ultrasonic envelope.
- **LED status ring:** on the mast at deck + 250 mm, visible all round, above the scan plane.
- **Lift handles:** two U-bars on the tub end walls (load path into the tub, not the lid).
- **Antenna provision:** clamp and stub antenna on the mast, below the pan stage and above the scan plane.
- **Docking/charging contacts:** on the rear bumper face, between the ultrasonics.
- **LiDAR guard:** top cap on a single post on the rear bearing, inside the mast's existing shadow.
- **Lens hoods** on the RGB and thermal lenses.
- **Tyre tread grooves** (×2).
- **M20 cable gland** at the mast base.
- **Rounded lid corners** (R15).
