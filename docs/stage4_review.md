# Stage 4 Review: CAD in the robot model

*params v1.3.0 · commit de3cf6b · 2026-10-17. Evidence: `cad/exports/{urdf_links,mass_properties}.json`,
`results/stage4/{consistency_metrics.json,summary.md,review_*.png}`, `calculations/results/stability_cad.json`.
Simulation results are not physical performance.*

## 1. What changed in the robot model

| | Stage 2/3 URDF | Stage 4 URDF |
|---|---|---|
| Visuals | boxes / cylinders | CAD meshes (coarse STL, 18,910 triangles, 0.95 MB) |
| Inertials | Stage 1 **budget** (45.7 kg incl. 11 kg spare payload + 15 % growth margin), diagonal box/cylinder tensors | **CAD** per link: mass, COM, full tensor (incl. products of inertia) |
| Collisions | primitives | primitives (unchanged, see §6) |
| Payload | always included in the chassis mass | optional `payload:=true` (11 kg ballast on the deck) |

### Per-link mass properties (CAD) vs the old budget split

| Link | Parts | Budget kg | **CAD kg** | Δ | CAD COM in link frame (mm) | Why it differs |
|---|---:|---:|---:|---:|---|---|
| base_link | 36 | 34.95 | **19.14** | −15.81 | (−2.2, −0.1, −12.8) | Budget included the 11 kg payload and 15 % growth margin; the CAD robot is empty |
| each wheel | 3 | 1.69 | **1.43** | −0.26 | (0, ±3.8, 0) | Wheel + hub + shaft only; bearing, housing and motor stay on the chassis |
| mast_link | 4 | 1.40 | **2.01** | +0.61 | (−0.9, 0, 475.7) | Mast now also carries the fixed pan stage (1.2 kg), status light and antenna |
| pan_link | 3 | 0.70 | **0.78** | +0.08 | (0, +7.3, 59.6) | Rotor ring + yoke + harness; +y offset = harness on the left arm |
| head_link | 1 | 1.90 | **1.20** | −0.70 | (−0.3, −0.2, 0.0) | Cameras + light envelope; the pan/tilt drive mass moved to the mast/pan links |
| **Total** | 51 | **45.70** | **28.83** | | | + 11 kg payload = **39.83 kg**, so **5.87 kg below** the Stage 1 design mass |

Consequence: Stage 1 sized the motors and battery for 45.7 kg. The CAD-loaded robot is 13 % lighter, which adds
margin to motor torque (point turn), traction and runtime. Nothing needs re-sizing.

![URDF meshes placed by forward kinematics, with link COMs](../results/stage4/review_meshes.png)

## 2. CAD ↔ URDF agreement (exact deviations)

| Quantity | Tolerance | **Measured deviation** |
|---|---|---|
| Total mass (URDF 28.831019 vs CAD 28.831028 kg) | ≤ 0.1 % | **3 × 10⁻⁷** (rounding) |
| Composite CG | ≤ 1 mm | **0.00002 mm** (−18.15, +0.09, 238.94 mm) |
| Inertia tensor about CG (Frobenius) | ≤ 1 % | **1.3 × 10⁻⁷**; principal moments 1.449 / 2.638 / 2.977 kg·m² in both |
| 10 frames vs CAD coordinate systems | ≤ 0.5 mm | **0.000 mm** |
| 6 frames vs CAD-measured bodies | ≤ 1 mm | **< 10⁻¹⁰ mm** |
| Mesh envelope vs CAD bounding box | ≤ 2 mm | **0.34 mm** (coarse STL) |
| Loaded (payload:=true) | ≤ 45.70 kg | 39.83 kg, CG (−13.1, +0.1, 262.7) mm, identical to the stability calculation (independent code path) |
| Per-part sanity in the exporter | | part boxes = SolidWorks component boxes; Σ link masses = assembly mass; SolidWorks vs mesh-integrated inertia 4 × 10⁻⁶ kg·m² / 0.008 % |

**What these checks do and do not show.** The CAD is generated from the same YAML as the URDF, so exact frame agreement
is expected by construction. What the checks prove is that the **CAD → URDF transfer is lossless**: transforms, units,
SolidWorks→ROS axes, inertia sign convention and parallel-axis combination. They do *not* independently validate the
design values (envelope masses, assumed densities); those remain engineering assumptions until components are chosen.

The inertia check earned its place: it caught a **sign error in the Stage 3 assembly export**. SolidWorks reports
products of inertia as +∫xy dm, and the export had not converted them to the tensor convention (D-040, now fixed).

## 3. Stability with the CAD CG (10° design slope)

| Case | Mass | CG (x, y, z) mm | Tip angle long / lat | **Margin long / lat** | Braking overturn ratio (1 m/s², < 1 = stable) |
|---|---:|---|---|---|---:|
| Stage 1 estimate | 45.7 kg | (0, 0, 236) | 41.6° / 45.4° | 31.6° / 35.4° | n/a |
| **CAD empty** | 28.8 kg | (−18.2, +0.1, 238.9) | 38.8° / 45.1° | **28.8° / 35.1°** | 0.35 |
| **CAD loaded** | 39.8 kg | (−13.1, +0.1, 262.7) | 36.8° / 42.4° | **26.8° / 32.4°** | 0.37 |

The real CG sits 13–18 mm **rearward** (mast, battery bay layout) and 27 mm **higher** when loaded than the Stage 1
estimate assumed. Margins dropped by ~3–5° and remain large. The tightest case is a longitudinal tip downhill-forward
(rearward CG shortens the rear half-base: 210 → 192–197 mm).

## 4. Gazebo: budget inertials (Stage 2) vs CAD inertials (Stage 4)

| Run | Stage 2 (budget) | Stage 4 (CAD) |
|---|---|---|
| 2 m forward / 90° turn | +0.21 % / +0.24° | +0.36 % / +0.33° |
| same, cameras on | +0.26 % / +0.34° | +0.37 % / +0.38° |
| loaded (payload:=true) | — | +0.31 % / +0.39° |
| turn ratio (separation multiplier 1.125) | 1.000 | 1.000, **no recalibration needed** |
| stop after cmd timeout | 0.86 s, 270 mm coast | 0.85 s, 266 mm |
| uneven ±10 mm | +0.10 %, roll 1.2°, pitch 1.5° | +0.05 %, roll 1.2°, pitch 1.5° |
| 10° ramp (empty / loaded) | −0.98 % | −1.06 % / −0.98 %, pitch 10.0° |
| cross-axle 20 / 30 mm | roll 2.4 / 3.6°, pitch 2.8 / 4.1° | roll 2.4 / 3.6°, pitch 2.9 / 4.2° |

**Honest reading:** the results barely moved, although the chassis mass changed by 16 kg. That is because the
simulated wheels are **velocity-commanded with unlimited torque** (D-016 caveat): the controller forces the wheel speeds
regardless of mass, and roll/pitch over obstacles is set by geometry. So these runs show that **nothing broke**, but
they are **not sensitive to inertia errors**. A mass-sensitive check would need torque-limited (effort) wheel actuation
with the Stage 1 motor torque curve, a possible later enhancement.

Also noted: the robot **coasts 266 mm** after commands stop: 0.5 s `cmd_vel_timeout` at 0.4 m/s (~200 mm) plus
deceleration at 1 m/s² (~80 mm). Acceptable for an inspection robot, but it is why Stage 5's Collision Monitor and a
shorter timeout near obstacles matter.

## 5. Mesh / visual check
- `review_meshes.png`: every mesh lands on its URDF frame. The LiDAR is at the lid front, the antenna behind the mast,
  the head and yoke on the pan axis, the wheels on their axles. Link COMs (red) are where expected.

## 6. Findings to decide before Stage 5

| # | Finding | Proposal |
|---|---|---|
| F1 | **Collision model is smaller than the robot**: the chassis collision box is 600 mm long, the real robot 720 mm (bumpers 40 mm + ultrasonics 20 mm each end). The E-stop, handles, LiDAR/guard and yoke have no collisions. Gazebo obstacles can penetrate up to 60 mm at the ends before contact (`review_collision.png`) | Add two cheap **bumper collision boxes** (incl. ultrasonics) to `base_link`; leave the small fittings out. No CAD/frame change |
| F2 | Nav2 must not use the collision box as the footprint | Generate the **Nav2 footprint from the CAD envelope** (720 × 540 mm, plus padding) in `gen_params.py` |
| F3 | Drive tests are insensitive to inertia (velocity-controlled wheels) | Optional later: effort-controlled wheels with the motor torque limit (0.96 N·m peak × 25 × η) to make sim dynamics mass-sensitive |
| F4 | 266 mm coast after a command loss | Stage 5: Collision Monitor stop/slow zones; consider `cmd_vel_timeout` 0.25 s |

![Collision primitives vs visual mesh](../results/stage4/review_collision.png)
