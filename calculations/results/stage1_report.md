# Stage 1 — Sizing Report
*Generated 2026-10-17 by `calculations/run_all.py` from `config/robot_params.yaml` v1.2.0. Do not edit by hand.*

All values are **calculated design estimates**, not measured performance.

## 1. Mass budget

Growth margin 15% on non-payload items; full 15 kg payload carried.

| Item | kg |
|---|---:|
| spare_capacity | 11.00 |
| chassis_structure | 8.05 |
| drive_modules_ex_motor | 6.75 |
| motors | 5.52 |
| electronics | 2.88 |
| mast_and_pan_tilt | 2.80 |
| battery | 2.68 |
| wiring_and_fasteners | 1.72 |
| bumpers_and_panels | 1.72 |
| navigation_sensors | 1.38 |
| cameras_and_light | 1.20 |
| **Total (design mass)** | **45.70** |

## 2. Drivetrain

### 2.1 Load cases (per wheel)

| Case | Duty | Force N | Wheel torque N·m | Motor torque N·m | ×margin | Limit N·m | Result |
|---|---|---:|---:|---:|---:|---:|---|
| flat_accel | intermittent | 9.4 | 0.94 | 0.046 | 0.069 | 0.96 | PASS |
| slope_steady | continuous | 22.8 | 2.28 | 0.112 | 0.169 | 0.32 | PASS |
| slope_start | intermittent | 25.8 | 2.58 | 0.127 | 0.191 | 0.96 | PASS |
| point_turn | intermittent+sustained | 52.4 | 5.24 | 0.259 | 0.388 | 0.96 | PASS |

- **Point turn is the sizing case.** The skid-steer lateral friction moment is 47.1 N·m, so each wheel needs 52.4 N, about 2.3× the 10° slope climb.
- Repeated point turns, unmargined, against rated torque: 0.259 ≤ 0.32 N·m → PASS
- Speed: wheel 95 rpm and motor 2387 rpm at 1.0 m/s; top speed at rated rpm is 1.26 m/s → PASS
- Motor: 24 V brushless DC, ~100 W, gear ratio 25:1. Peak mechanical power per wheel is only 9 W, so **torque, not power, sizes the motor**.

### 2.2 Traction

- Available per wheel: 78.5 N on the flat and 77.3 N on 10°.
- Point turn PASS, slope start PASS.
- Skid-steer feasibility: L/B = 0.875 ≤ μ_long/μ_lat = 1.40 → PASS

### 2.3 Wheel diameter comparison

Step climbing (4WD, quasi-static): h/r ≤ 2μ²/(1+μ²) gives 0.658 dry (μ=0.7) and 0.529 damp (μ=0.6). A 15 % margin is applied. Design step: 40 mm. Gear ratio is re-chosen per wheel for equal top speed.

| D mm | Wheel kg | Robot kg | Gear ratio | Motor torque (turn) N·m | h/r | Step dry | Step damp | Length m | Fits | Pick |
|---:|---:|---:|---:|---:|---:|---|---|---:|---|---|
| 125 | 0.42 | 42.7 | 17.1 | 0.221 | 0.640 | **FAIL** | **FAIL** | 0.625 | PASS |  |
| 150 | 0.60 | 43.6 | 20.5 | 0.226 | 0.533 | PASS | **FAIL** | 0.650 | PASS |  |
| 175 | 0.82 | 44.5 | 23.9 | 0.231 | 0.457 | PASS | **FAIL** | 0.675 | PASS |  |
| 200 | 1.07 | 45.7 | 27.3 | 0.237 | 0.400 | PASS | PASS | 0.700 | PASS | **✔** |

Rule: pick the smallest wheel that climbs the design step on damp floors and fits the length limit. Motor torque is nearly the same for every diameter, because the gear ratio scales with radius.

## 3. Power and battery

| Phase | Time fraction | Wheel W | Electrical W (incl. margin) |
|---|---:|---:|---:|
| stationary_inspection | 0.40 | 0.0 | 0.0 |
| cruise_inspection_speed | 0.40 | 5.4 | 10.3 |
| cruise_max_speed | 0.10 | 13.4 | 25.7 |
| slope_climb | 0.05 | 36.4 | 69.6 |
| point_turn | 0.05 | 25.1 | 48.1 |

| Hotel load | W |
|---|---:|
| onboard_computer | 20.0 |
| lidar | 7.0 |
| rgb_camera | 2.5 |
| thermal_camera | 1.5 |
| networking | 6.0 |
| pan_tilt_servos | 4.0 |
| aux_sensors | 3.0 |
| inspection_light | 2.5 |
| motor_controllers_idle | 4.0 |

- Average power: hotel 50.5 W + drive 12.6 W = **63.1 W**. Hotel loads dominate, so the computer and networking are the main levers for runtime.
- Mission energy (2 h): 126 Wh. Required nominal pack (25 % reserve, 90 % usable window, 85 % end-of-life): **220 Wh**.
- Mass–energy iteration converged in 3 steps at 45.3 kg and 8.57 Ah. Smallest standard pack: 10 Ah.
- Selected: LiFePO4 8S 25.6 V 10 Ah = 256 Wh, 2.33 kg → PASS
- Runtime with a new pack (90 % usable): 3.65 h. Energy left at mission end on an aged pack: 36%.
- Current: highest mission-phase average 4.7 A (0.47 C, limit 1.0 C) → PASS. Worst transient with all four motors at rated power: 548 W = 21.4 A (2.14 C, limit 3.0 C pulse) → PASS. **BMS and main fuse must be rated ≥ 30 A.**
- LiFePO4 was chosen over NMC for thermal-runaway safety in an industrial setting, at about 30 % higher pack mass.

## 4. Stability

CG height estimate: **236 mm** (from mass items at reference heights; replaced by CAD mass properties in Stage 4).

| Axis | Half-base mm | Static tip angle | Margin on 10° slope |
|---|---:|---:|---:|
| longitudinal | 210 | 41.6° | 31.6° |
| lateral | 240 | 45.4° | 35.4° |

- Emergency braking at 1.0 m/s² downhill on 10°: overturning/restoring = 0.32 → PASS. The limit before tipping is 6.9 m/s².
- Slides before tipping (μ < half-base/h): True. On a hard stop the robot skids rather than rolls over.
- Camera axis height 1.000 m (target 1.0 m) → PASS

## 5. Architecture trade

| Option | Weighted score | Rationale |
|---|---:|---|
| A_rigid_4wd_skid_steer | 4.00 | Simplest; but on uneven floors one wheel can unload (3 points define a plane), hurting traction and odometry. |
| C_4wd_skid_steer_passive_compliance | 3.95 | Rigid chassis plus elastomer-isolated drive modules and semi-pneumatic tyres keep all four wheels loaded on uneven floors and gratings at little extra cost. |
| B_rocker_bogie | 2.45 | Excellent rough terrain, but 6 wheels/differential linkage is overkill for concrete plant floors and multiplies CAD, URDF and simulation effort. |

Weights: mechanical_complexity 0.20, manufacturability 0.15, obstacle_capability 0.15, stability 0.15, cad_and_sim_workload 0.15, odometry_and_control_quality 0.10, indoor_plant_suitability 0.10.

Sensitivity (each weight ±0.05, renormalised; 14 variants): A_rigid_4wd_skid_steer wins 12, C_4wd_skid_steer_passive_compliance wins 2.

