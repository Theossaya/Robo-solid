# Stage 3 Gate Pack: SolidWorks CAD (params v1.3.0)

*2026-10-17. Status: **PASSED (approved by the user 2026-10-17).** All figures come from recorded results. Simulation results are
not physical performance (CLAUDE.md rule 5).*

## 1. What Stage 3 delivers

| Area | Content |
|---|---|
| CAD (36 parts, 2 assemblies) | Master layout; chassis tub, lid with access panel and doubler, tray, battery + connector + hatch cover; drive module ×4 (wheel, hub, shaft with circlip groove, 6202 bearing + housing, gearmotor, tail bracket); mast, pan stage (fixed + rotating ring), 200 mm tilt yoke, chamfered sensor head (lens hoods, cable gland, rear cover), harness route R2; LiDAR + guard + M12 bulkhead, IMU, bumpers + strips, ultrasonics, E-stop, status light, handles, antenna, docking contacts, gland |
| Single source of truth | Every part is script-built (`cad/scripts/`) from `robot_params.yaml` → `cad_params.json` / `equations.txt`; per-part linked equation subsets drive the key dimensions |
| CAD → robot interface | 10 named ROS-frame coordinate systems; `cad/exports/mass_properties.json` (mass, CG, inertia tensor in ROS axes, bbox, per-component, frames, measured geometry, params/SolidWorks/git metadata) |
| Verification tooling | `audit_cad.py` (measured / requirement / margin + metadata + service-access table), `check_part.py`, `rebuild_all.ps1`, `test_cad_consistency.py`, pan/tilt and cross-axle analyses |

## 2. Verification results (full regeneration from source)

| Check | Result |
|---|---|
| Part rebuild health | **36/36** parts rebuild cleanly |
| CAD audit | **25/25 PASS** (`cad/exports/audit_report.md`) |
| Envelope | 720 × 540 × 1045 mm (limits 800 × 600; margins 80 / 60 mm) |
| Ground clearance | 65.0 mm (≥ 60; margin 5.0) · gearmotor-to-floor gap 4.5 mm (≥ 3; margin 1.5) |
| Static interference | 0 |
| Pan/tilt | CAD sweep incl. harness: 0 collisions (18 poses) · analytic minimum clearance **14.0 mm** (target ≥ 12) · worst case after tolerance stack 12.5 mm · harness 22.2 mm from the moving head |
| Mass / CG | CAD 28.83 kg empty; +11 kg spare payload = 39.83 kg vs 45.70 kg budget (margin 5.87 kg) · CG y +0.1 mm, x −18.2 mm, z 238.9 mm (empty) **[erratum 2026-10-17: originally quoted as x −20.6 / z 238 from the incomplete pre-panel run; the audit evidence (88b6b1c) always showed −18.2 / 238.9]** |
| LiDAR | Occluded sector 8.0° (≤ 15°), rear only (mast + guard post) · bulkhead plug 18 mm below the scan plane |
| Battery | Slide-out path clear; side 10 mm / top 20 mm hatch margins; connector reachable through the hatch |
| Service access | Battery, connector, hatch cover, electronics (A1), pan/tilt actuators, LiDAR (C), camera mounts: **OK** · gearmotors: **accepted (B0 procedure)** |
| CAD ↔ Xacro | 20 checks pass (frames vs CSYS ≤ 0.5 mm, vs measured bodies ≤ 1 mm, wheels, wheelbase/track, ground clearance); 2 xfail by design (mass/CG until Stage 4) · colcon 29 tests, 0 failures |
| Stage 1 sizing | 8/8 design checks, 15/15 tests |
| Gazebo (box model) | 2 m forward +0.21 % / +0.26 % (cameras); 90° turn +0.24° / +0.34°; stop 0.86 s; uneven ±10 mm +0.10 %; 10° ramp climbed (pitch 10.0°); cross-axle 20 mm: roll 2.4° / pitch 2.8° / lateral +4 mm; 30 mm: roll 3.6° / pitch 4.1° / lateral −13 mm |

## 3. Decisions made in Stage 3
D-017 … D-038 in `docs/decisions.md`. The ones you approved: D-022/023 (65 mm clearance, raised tilt axis),
D-030 (P-001), D-031 (P-002), D-032 (X-001, rigid chassis kept with a 10 mm cross-axle operating limit),
D-035 (A1), D-036 (B0), D-037 (C).

## 4. Known limitations and items carried forward

| # | Item | Carried to |
|---|---|---|
| 1 | **Lid ligament between the access opening and the mast flange is exactly at its 25 mm minimum (margin 0.0)**; the lid is the mast foundation | Stage 8 FEA (lid + doubler under mast loads) |
| 2 | Rigid chassis: wheels unload to 0 % beyond 11.2 mm warp (analytic); operating limit 10 mm. Gazebo tyres are rigid, so sim loads are not physical | Requirement `cross_axle_limit`; field validation |
| 3 | Battery-hatch cover bottom edge seals only on the 2.5 mm floor strip (IP54 weak point); threads in 2.5 mm aluminium → use rivet / clinch nuts | Detail design |
| 4 | URDF still uses Stage 1 budget inertials; CAD mass/CG/inertia are exported but not yet used | **Stage 4** |
| 5 | Envelope parts (battery, electronics, motors, sensors, pan/tilt drive) are budget-mass envelopes, not vendor models | Component selection |
| 6 | Chassis is a welded tub (shell), not true sheet metal with a flat pattern | Detail design (optional) |
| 7 | Sim wheel joints are velocity-commanded (no motor torque limits); the turn calibration (1.125) is sim-only | Hardware calibration |
| 8 | Some sketches are equation-driven only in size (positions set by scripts; square sketches drive one side; script-drawn polygons such as the chamfered head are not dimension-driven) | Accepted (scripts regenerate from YAML) |
| 9 | Head x-z section (chamfered polygon) is not equation-driven; changing head size means re-running the script | Accepted |

## 5. Gate request
Approve Stage 3 (CAD) → start **Stage 4**: swap the CAD meshes and mass properties into the robot model, and turn the
two xfail CAD↔Xacro checks into hard checks.
