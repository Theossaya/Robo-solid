# Engineering Decisions Log

| # | Date | Decision | Reason | Alternatives considered |
|---|---|---|---|---|
| D-001 | 2026-10-16 | ROS 2 Jazzy + Gazebo Harmonic on WSL2 Ubuntu 24.04 | Tier 1 on 24.04, supported until May 2029, best-tested pairing for every tool in this plan | Lyrical + Jetty (needs Ubuntu 26.04, newer and less tested); native Windows ROS (poorly supported) |
| D-002 | 2026-10-16 | One parameter file (`config/robot_params.yaml`) feeds CAD, xacro and controller params | Keeps CAD and the robot model numerically consistent, and the consistency can be tested | Agent manually keeping files in sync |
| D-003 | 2026-10-16 | CAD built with version-controlled pywin32 scripts; MCP used for inspection | MCP is immature and has no sheet-metal tools; scripts can be reproduced | MCP only; manual CAD |
| D-004 | 2026-10-16 | Hand-generated xacro instead of an automatic SolidWorks→URDF exporter | sw_urdf_exporter only targets ROS 1 / SW 2018; SW2GZ is early-stage | SW2GZ (kept as an optional cross-check) |

| D-005 | 2026-10-17 | WSLg uses the Intel GPU through Mesa d3d12 (`GALLIUM_DRIVER=d3d12` in `~/.bashrc`) | The default was llvmpipe (CPU). d3d12 gives OpenGL 4.1 on Iris Xe, which is enough for Gazebo ogre2 | Software rendering; dual-boot Ubuntu |
| D-006 | 2026-10-17 | Pin `mcp<2` in the Windows venv | The SolidWorks MCP server uses `Server.list_tools()`, which mcp 2.x removed | Patch the vendor server |
| D-007 | 2026-10-17 | Size the motors on the skid-steer point turn: M = μ_lat·W·L/2, F_side = M/B + Crr·W/2 | Turning needs about 2.3× the per-wheel force of a 10° climb; slope-only sizing would undersize the motors | Slope/acceleration-only sizing (as in the original outline) |
| D-008 | 2026-10-17 | Wheel Ø200 mm (was Ø150 in the outline) | Smallest wheel that climbs a 40 mm step on damp concrete (μ=0.6) with 15% margin, using h/r ≤ 2μ²/(1+μ²). Motor torque is unchanged because the gear ratio scales with radius | Ø150/175: pass dry, fail damp |
| D-009 | 2026-10-17 | LiFePO4 8S 25.6 V 10 Ah; BMS/fuse ≥ 30 A | 220 Wh needed (2 h, 25% reserve, aged pack); LiFePO4 resists thermal runaway in an industrial setting; worst transient 21 A = 2.1 C | NMC 7S (about 30% lighter, less safe) |
| D-010 | 2026-10-17 | **Approved by user.** Baseline: rigid 4WD skid-steer + semi-pneumatic tyres, with provision for elastomer drive-module mounts | Trade: A 4.00 vs C 3.95, A wins 12/14 sensitivity variants. Wheel unloading to be checked in Stage 2 | Passive compliance from the start; rocker-bogie (2.45) |
| D-011 | 2026-10-17 | Pan range ±170° with cable wrap | ±180° needs a slip ring (cost, noise on camera signals) | Slip ring |
| D-012 | 2026-10-17 | Point turns only on level floors; arc turns (R ≥ 1 m) on slopes | Rough check: turn 52 N + slope 23 N ≈ 75 N per wheel vs ≈ 77 N traction available on average on 10°, before uphill wheels unload, so no usable margin | Size for pivot-on-slope (much larger motors) |
| D-013 | 2026-10-17 | SIM `wheel_separation_multiplier` = 1.125 (effective track 0.540 m) | Measured w_gt/w_cmd = 0.889 at 0.5 rad/s point turn (skid-steer scrub). After calibration the ratio is 1.000. **Sim-only**; a real robot must be recalibrated on its own floor | Leave at 1.0 and rely on IMU yaw only |
| D-014 | 2026-10-17 | diff_drive odometry from wheel velocity states (`position_feedback: false`) | With position feedback, the reported twist was about 2.4% high (0.4095 vs 0.4000 m/s) while pose stayed exact; the EKF fused the bias (+2.7% distance). Velocity feedback: EKF within 0.1% of ground truth. Lag (1–4 ms) and /clock were ruled out (`tools/wsl/ekf_diag.*`, `clock_check.sh`) | Fuse wheel pose instead of twist; tune covariances |
| D-015 | 2026-10-17 | EKF fuses wheel vx/vy + gyro yaw rate only (no absolute IMU heading) | Skid-steer wheel yaw is wrong by about 12% uncalibrated; a real low-cost IMU has no drift-free heading, so using sim's perfect orientation would hide drift | Fuse IMU orientation |
| D-016 | 2026-10-17 | D-010 confirmed: rigid chassis is adequate, so elastomer mounts are not needed for odometry | Uneven ±10 mm patch: distance +0.06%, yaw drift 0.07°, lateral 4 mm (results/stage2/drive_test_uneven.json). Caveat: rigid-body sim with ideal velocity joints | Switch to Option C mounts |

## Stage 0 environment log (2026-10-17)

| Check | Result | Evidence |
|---|---|---|
| WSL memory | 10 GB (`.wslconfig`) | `free -g` |
| ROS 2 | Jazzy, all core + optional packages installed (incl. opennav_docking, nav2_route, collision monitor, foxglove/rosbridge) | `results/stage0/ros_smoke.txt` |
| Gazebo | Harmonic, gz-sim 8.15.0 | same |
| ROS smoke tests | 18/18 pass (packages, talker/listener, headless gpu_lidar, ros_gz_bridge LaserScan) | same |
| GPU rendering | D3D12 (Iris Xe); gpu_lidar, **thermal** and RGB camera sensors all publish headless | `results/stage0/gpu_check.txt` |
| SolidWorks API | SW 34.0.0 (2026); Simulation + Motion add-ins load; 6061 block mass 0.270 kg = hand calc; SLDPRT/STEP/STL export | `cad/exports/smoke_test/report.json` |
| SolidWorks MCP | Handshake OK, 95 tools (after mcp<2 pin) | `tools/check_sw_mcp.py` |

**Notes / follow-ups for Stage 2**
- `gz sim` sometimes segfaults on shutdown (`pkill`). This is a teardown crash only; every test had passed before it.
- Sensor message rates in headless mode looked low (~2–4 Hz measured with `gz topic -e`, which includes tool overhead). Measure the real-time factor and sensor rates properly in Stage 2 before tuning Nav2.
- No default `Part.prtdot` on this SolidWorks install; scripts fall back to the bundled MBD template. Set proper ISO templates during Stage 3.

**Gate: PASSED.**

## Stage 1 gate
**PASSED 2026-10-17**: requirements, sizing and architecture (Option A) approved by the user. Baseline frozen as robot_params.yaml v1.0.0.

## Stage 2 log (2026-10-17): box-model robot in simulation

Evidence: `results/stage2/drive_test_{calibrated,calibrated_cameras,uneven,ramp10}.json` (final), `drive_test_baseline.json` (pre-calibration). URDF tests: `colcon test --packages-select rover_description` → 6/6.

| Gate check | Target | Result (cameras off / on) |
|---|---|---|
| Drive until EKF says 2 m | ground truth within 5 % | **+0.30 % / +0.28 %** |
| Turn until EKF says 90° | ground truth within 5° | **+0.30° / +0.45°** |
| cmd_vel timeout stop | < 2 s | **0.86 s** (coasts 0.27 m from 0.4 m/s) |
| TF tree | clean, sensors at design positions | LiDAR 0.320 m, camera axis 1.000 m above floor |
| URDF consistency | geometry/mass/limits = YAML | 6/6 tests pass |

Extra checks:
- **Uneven ±10 mm patch:** +0.06 % distance, 0.07° yaw drift, so a rigid chassis is fine (D-016).
- **10° ramp:** climbs (z gain 0.347 m over 2.5 m); −0.98 % horizontal distance, as expected because 2D odometry counts along-slope distance.
- **Arc v=0.4, w=0.3:** EKF vs ground truth −0.044 m over 2.1 m and 0.01° yaw. Some residual arc slip; Nav2/SLAM will correct it in Stage 5.

**Known simulation limitations (do not claim as physical performance):**
- Wheel joints are velocity-commanded, so motor torque limits aren't modelled. The ramp and turn tests check traction and kinematics, not motor sizing (motor sizing is covered by Stage 1 calculations).
- Rigid wheels and floor: no tyre deflection. The calibrated separation multiplier is valid for the sim only.
- Real-time factor on this machine: about 0.45 without cameras and 0.25 with RGB camera rendering. Use `cameras:=false` for drive and navigation work.

**Gate: PASSED** (automated tests).

## Stage 3 (2026-10-17): SolidWorks CAD, pending review

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-017 | 2026-10-17 | CAD is script-built (pywin32) from `cad_params.json`; each part links `equations.txt`, and key sketch/feature dimensions are equation-driven (`"D1@Sketch1" = "chassis_length"`) | Reproducible and diff-able; one source of truth. Positions are set by the scripts from the same values | Hand-modelled CAD; MCP-only |
| D-018 | 2026-10-17 | Top-down modelling in robot coordinates; drive module is one subassembly placed ×4 (right side rotated 180°) | Parts drop in at the origin with no mates to manage; module reuse | Bottom-up mates |
| D-019 | 2026-10-17 | Battery turned 90° and removed sideways through a left-wall hatch between the wheels | Rear removal is blocked by the rear gearmotors | Top removal (needs lid and tray off) |
| D-020 | 2026-10-17 | IMU on the electronics tray at y = +135 mm; pan housing 45 mm tall | Packaging clashes with the electronics box and head found before build | — |
| D-021 | 2026-10-17 | Envelope parts carry budget masses through a per-part document density | The mass-override API isn't settable from pywin32; custom material libraries need a global settings change | Mass override; .sldmat library |

**Audit (`cad/exports/audit_report.md`): 13 checks, 11 PASS, 2 ISSUES, reported but not fixed:**
1. Gearmotor vs chassis floor: 581 mm³ each, all four modules (Ø56 motor on a 100 mm axle that is 30 mm above the chassis underside).
2. Pan/tilt sweep: the head hits the yoke base plate and pan housing at |tilt| ≥ 30° (tilt axis 59 mm above the base plate; head half-diagonal 75 mm).
Passes: envelope 720 × 540 mm, clearance 70 mm, wheel positions and contact, L/R motor gap 10 mm, mass 40.3/45.7 kg, CG y −0.7 mm, LiDAR blind sector 8° (mast, rear), battery path clear.

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-022 | 2026-10-17 | **Approved by user.** Ground clearance 70 → 65 mm | Fixes gearmotor/floor clash (581 mm³ ×4); leaves 4.5 mm motor-to-floor gap; still ≥ 60 mm requirement. CG estimate 240 → 236 mm | Ø52 gearmotor (1.5 mm gap, supplier risk); Ø210 wheel (longer robot, Stage 1 resize) |
| D-023 | 2026-10-17 | **Approved by user.** Tilt axis 110 → 135 mm above pan axis; mast 620 → 600 mm; yoke arms 80 → 105 mm. Camera axis stays 1.000 m | Head (half-diagonal 75 mm) hit the yoke plate and pan housing at \|tilt\| ≥ 30°; now 9 mm swept clearance | Restrict tilt to ±15° (fails requirement); smaller head (still collides) |

### Re-verification after v1.1.0 (2026-10-17)
| Stage | Result | Evidence |
|---|---|---|
| Stage 1 sizing | 8/8 design checks, 15/15 tests; tip margins 31.6° long / 35.4° lat | `calculations/results/stage1_report.md` |
| URDF consistency | 6/6 | `colcon test rover_description` |
| Stage 2 drive tests | 2 m: +0.31 % (+0.23 % cameras on); 90°: +0.31°; uneven +0.01 %; ramp −0.81 %; stop 0.90 s | `results/stage2/drive_test_*.json` |
| CAD audit | **13/13 PASS**: no static interference; pan/tilt sweep collision-free (18 poses); motor-floor gap 4.5 mm; 21/21 parts rebuild cleanly | `cad/exports/audit_report.md` |

Incident: SolidWorks went down mid-rebuild (Windows RADAR_PRE_LEAK event for SLDWORKS.exe after several hours of scripting). The rebuild resumed in a fresh instance and the layout part was rebuilt separately. An unsaved user document ("Part1") open in the old instance was lost.

## Stage 3 closure (2026-10-17)

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-024 | 2026-10-17 | **Approved list implemented:** hollow 3 mm ABS bumpers + rubber strips, rear-wall E-stop, mast LED status ring, end-wall lift handles, mast antenna provision, rear docking contacts, single-post LiDAR guard, lens hoods, tyre grooves, M20 mast-base gland, R15 lid corners | All inside the existing 720 × 540 mm envelope; nothing new in the LiDAR scan plane except the guard post, which sits inside the mast's 8° shadow; mass 29.26 → 28.17 kg | Lid-top E-stop/handles (would cut the scan plane 50 mm above the lid) |
| D-025 | 2026-10-17 | Each part links a generated subset of `equations.txt` (`cad/params/parts/<part>.txt`) holding only the globals it uses | SolidWorks LinkToFile cost grows ~n^1.6 (116 lines → 98 s per part); subsets take ~2 s. `equations.txt` stays the master | Link the full file (too slow); unlinked globals |
| D-026 | 2026-10-17 | Ten named CSYS in `rover.SLDASM` matching the ROS frames; `cad/exports/mass_properties.json` exported on every assembly build (mass, CG, inertia about CG in ROS axes, bbox, per-component, frames, measured geometry, params/SolidWorks/git metadata) | One traceable CAD → robot-model interface for Stage 4 | Manual mass-property copying |
| D-027 | 2026-10-17 | `test_cad_consistency.py`: URDF frames vs CAD CSYS (0.5 mm) and vs CAD-measured bodies (1 mm); wheels, wheelbase/track, ground clearance. Mass/CG marked xfail until Stage 4 | The URDF still carries Stage 1 budget inertials on purpose | — |
| D-028 | 2026-10-17 | Tyre radial stiffness 40 N/mm (A; sensitivity 20/80) for the cross-axle analysis | Typical for a semi-pneumatic 200 × 60 mm tyre; no supplier selected yet | — |
| D-029 | 2026-10-17 | Audit reports measured, requirement and margin, plus params version, git commit/dirty flag, audit-script hash and last commit, SolidWorks version and timestamp | Traceable and re-runnable evidence | — |

### Open items waiting for the user (not implemented)
- **P-001** pan/tilt clearance: C10 head-edge chamfer + yoke width 190 → 200 mm → minimum 9.0 → 14.0 mm (`docs/stage3_closure.md` §1).
- **P-002** camera cable route R2 (radial port, outside left arm, axial entry; 17–22.5 mm clearance vs 1.0 mm for R1): needs a Ø16 left-arm bore and a pan-housing port (§2).
- **S-001…S-003** service access: electronics behind the lid, gearmotors not axially removable, LiDAR cable through the lid (§3).
- **X-001** cross-axle: a rigid chassis lifts a wheel above 11.2 mm warp; 0 % minimum load at +20/+30 mm. Reopen D-010 or accept an operating limitation (§7).

## Stage 3 closure: approved changes (2026-10-17, params v1.2.0)

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-030 | 2026-10-17 | **Approved by user (P-001).** Head edges parallel to the tilt axis chamfered 10 mm; yoke width 190 → 200 mm | Minimum swept head clearance 9.0 → 14.0 mm (plate 14.2, arms 14.0, housing 14.5); 12.5 mm worst-case after the 1.5 mm tolerance stack. Camera height, ranges, frames and envelope unchanged | Chamfer only (arms stay at 9 mm); keep 9 mm |
| D-031 | 2026-10-17 | **Approved by user (P-002).** Camera harness route R2: pan stage split into a fixed body + 12 mm rotating ring with an Ø10 radial grommet port; under the yoke plate; up the outside of the left arm (3 clips); axial entry through an Ø16 left-arm bore into a head gland; tilt actuator on the right arm | Route R1 (inside the arm) had 1.0 mm clearance (pinch). R2: 22.2 mm min to the moving head; CAD sweep incl. harness collision-free. Port reduced Ø14 → Ø10 after the audit found a 1 mm overlap with the yoke plate | R1; slip ring |
| D-032 | 2026-10-17 | **Approved by user (X-001).** Keep the rigid chassis (D-010 stands); requirement `cross_axle_limit` = 10 mm: cross diagonal obstacles > 10 mm at ≤ 0.2 m/s, square-on | Wheel lift-off from 11.2 mm warp (40 N/mm tyres); elastomer mounts can't fix 20–30 mm warp; a pivot axle is an architecture change | Reopen D-010 (pivoting front axle) |
| D-033 | 2026-10-17 | Battery connector on the battery's hatch-side face; gasketed 2 mm battery-hatch cover with 6× captive M4; 3 mm camera-head rear service cover with 4× M3 | Approved provisions; reachable without opening the lid. Flags: hatch-cover bottom seal relies on the 2.5 mm floor strip; use rivet/clinch nuts, not threads in 2.5 mm aluminium | — |
| D-034 | 2026-10-17 | Pan/tilt analysis reports the head-gland axial gap (8.0 mm, constant at all tilts) separately from the swept clearances | The gland is on the tilt axis and is the harness termination; mixing it into sweep metrics gave misleading 8.0 / 3.1 mm values | — |

### Service-access proposals waiting for approval (`docs/service_access_proposals.md`)
- **A1** top access panel in the lid (recommended over A2, the right-side slide-out tray).
- **B0** keep the wheel-side gearmotor removal sequence with design aids (recommended over B1, a flange coupling: +0.5 kg and it would cut the 10 mm motor tip gap to ~2 mm).
- **C** IP67 M12 bulkhead for the LiDAR (recommended).

## Service access: approved changes (2026-10-17, params v1.3.0)

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-035 | 2026-10-17 | **Approved by user (A1).** Electronics access panel: 200 × 240 mm lid opening (x −40…+160 mm), 3 mm 5052 panel + 1 mm EPDM gasket, 8× captive M5 into clinch nuts in a 3 mm doubler frame under the lid. Overlap 20 mm, reduced to 12 mm on the guard-post side | Boards, fuses, connectors and the compute unit reachable without the lid (66.7 % of the box in plan); no sensor or frame moves; lid ligaments 25.0 mm to the mast flange (**at its minimum**) and 16 mm to the guard post; panel edge 4 mm from the post. Lid 2.07 → 1.68 kg; panel + doubler +0.69 kg | A2 right-side slide-out tray (moves the IMU and ultrasonic, cuts both side walls) |
| D-036 | 2026-10-17 | **Approved by user (B0).** Keep the wheel-side gearmotor removal; design aids: shaft circlip groove; documented procedure `docs/procedures/gearmotor_replacement.md` | Lid removal is needed for motor lift-out in every option; a flange coupling (B1) costs 0.5 kg and would cut the 10 mm motor tip gap to ~2 mm | B1 flange coupling |
| D-037 | 2026-10-17 | **Approved by user (C).** IP67 M12 8-pin bulkhead in the lid at (205, +50) mm with a right-angle LiDAR plug; replaces the open Ø20 cable hole | LiDAR removable from above with the lid closed; better sealing; plug top 18 mm below the scan plane (≥ 10 mm required) | Open cable hole |
| D-038 | 2026-10-17 | SolidWorks is restarted before every full rebuild; a single transient "extrusion failed" on an unchanged part is retried once and logged | One transient failure seen (battery-hatch cover) right after a fresh SolidWorks start; it rebuilt cleanly on retry with identical source | — |

## Stage 3 gate
**PASSED 2026-10-17**: CAD approved by the user (params v1.3.0; evidence `docs/stage3_gate.md`, audit 25/25 PASS on clean commit b6b16c2). Carried forward: lid ligament at its 25 mm minimum (Stage 8 FEA), cross-axle operating limit, hatch-cover bottom seal, URDF inertials (Stage 4).

**Erratum (2026-10-17):** `docs/stage3_gate.md` quoted the empty-robot CG as x −20.6 / z 238 mm. Those numbers came from the incomplete rebuild run (before the A1 access panel was built). The committed audit evidence (88b6b1c, clean commit b6b16c2) shows x −18.2, y +0.1, z 238.9 mm. All checks were PASS either way; the gate pack is corrected and marked.

## Stage 4: CAD into the robot model (2026-10-17)

| # | Date | Decision | Reason | Alternatives |
|---|---|---|---|---|
| D-039 | 2026-10-17 | URDF link inertials (mass, COM, full tensor) and visual meshes come from the CAD (`export_urdf_links.py` → `urdf_links.json` + `meshes/*.stl`); collisions stay primitives | One traceable source for the simulated dynamics; primitives keep Gazebo fast on the iGPU. Links: base (all chassis-fixed parts incl. fixed drive parts), 4 wheels (wheel + hub + shaft), mast (tube, fixed pan stage, light, antenna), pan (rotor, yoke, harness), head | Keep budget estimates; mesh collisions (slow) |
| D-040 | 2026-10-17 | SolidWorks products of inertia are +∫xy dm, so the off-diagonal terms are negated for URDF (tensor convention). Verified every export against a mesh-integrated tensor (agreement 4 × 10⁻⁶ kg·m² off-diagonal, 0.008 % diagonal) | The Stage 3 `mass_properties.json` had copied the raw SolidWorks sign; the new hard inertia check caught the mismatch (18.9 %); the exporter is fixed and labels the convention | — |
| D-041 | 2026-10-17 | URDF = empty CAD robot (28.83 kg) by default; `payload:=true` adds the 11 kg Stage 1 spare payload (deck, Stage 1 CG reference; visual + inertial, no collision) | Separates the as-designed robot from the loaded test case; loaded mass 39.83 kg ≤ 45.70 kg budget (hard test) | Always loaded |
| D-042 | 2026-10-17 | CAD↔Xacro mass, CG and inertia comparisons are **hard checks** (mass ≤ 0.1 %, CG ≤ 1 mm, inertia ≤ 1 % Frobenius), plus a mesh-envelope check (≤ 2 mm) and an export-freshness check | Stage 4 gate requirement | — |
| D-043 | 2026-10-17 | Coarse STL quality for visual meshes (18,910 triangles total, ~0.95 MB) | Rendering budget on the Iris Xe iGPU | Fine STL |

## Stage 4 gate (automated: all tests green, rollover margins positive)
**PASSED 2026-10-17** (params v1.3.0):
- CAD → URDF export: 8 links, link masses sum = assembly 28.831 kg, part boxes match SolidWorks, inertia agrees with the mesh-integrated tensor (4 × 10⁻⁶ kg·m², 0.008 %).
- ROS tests: 31/31 hard checks (mass ≤ 0.1 %, CG ≤ 1 mm, inertia ≤ 1 %, meshes ≤ 2 mm, all frames), colcon 33 tests, 0 failures, no xfails.
- Stability with CAD CG (`calculations/results/stability_cad.json`): empty 28.8° / 35.1° and loaded 26.8° / 32.4° margins (long / lat) on the 10° slope; braking ratio 0.35 / 0.37.
- Gazebo with CAD inertials (`results/stage4/summary.md`): 2 m +0.31…+0.37 %, 90° +0.33…+0.39° (empty, cameras, loaded); turn ratio 1.000, so the separation multiplier is unchanged; uneven +0.05 %; ramp 10° empty/loaded climbed; cross-axle 20/30 mm traversed.
- Note: the first 30 mm cross-axle attempt failed to start because of leftover sim processes (RTF dropped 0.46 → 0.17). `tools/wsl/clean_sim.sh` now runs before every drive test.
