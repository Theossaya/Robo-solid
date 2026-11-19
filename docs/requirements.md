# Requirements Specification — Autonomous Inspection Rover
*Generated from `config/robot_params.yaml` v1.3.0 (stage1-approved) by `python -m calculations.run_all`. Edit the YAML, not this file.*

## 1. Mission
Patrol an indoor or semi-structured oil & gas facility. Carry visual and thermal inspection sensors, stop at predefined inspection points, capture images of pipes and equipment, detect visible corrosion, record location and severity, and return results to an operator.

**Scope:** a digital design and simulated robotic system. It is **not** a certified field robot and is **not** rated for hazardous areas (ATEX/IECEx). Every performance figure is a calculation or a simulation result.

## 2. Mission requirements

| ID | Value | Unit | Kind | Note |
|---|---|---|---|---|
| payload_mass | 15.0 | kg | **Required** | Inspection payload capacity incl. mast, pan/tilt and sensors; remainder is spare for future kit |
| max_speed | 1.0 | m/s | **Required** |  |
| inspection_speed | 0.4 | m/s | **Required** | Outline range 0.3-0.5 m/s |
| slope | 10.0 | deg | **Required** | Sustained climb at inspection speed, longitudinal and lateral |
| runtime | 2.0 | h | **Required** | Mixed inspection duty, see power.duty_profile |
| energy_reserve_fraction | 0.25 | - | **Required** | Fraction of usable (aged) pack energy still available at mission end |
| max_width | 0.6 | m | **Required** |  |
| min_ground_clearance | 0.06 | m | **Required** | Outline range 60-80 mm |
| pan_range_deg | -170.0 to 170.0 | deg | **Required** | +/-180 would need a slip ring; cable wrap chosen |
| tilt_range_deg | -45.0 to 90.0 | deg | **Required** |  |
| max_length | 0.8 | m | Assumption | Fits 900 mm plant walkways with turning room |
| max_acceleration | 0.5 | m/s^2 | Assumption |  |
| slope_start_acceleration | 0.25 | m/s^2 | Assumption | Hill start on max slope |
| step_height | 0.04 | m | Assumption | Cable covers, drain grates, door thresholds |
| camera_axis_height | 1.0 | m | Assumption | Typical pipe-rack lower tier; tilt covers higher tiers |
| point_turn_on_flat | True | - | Assumption | Point turns required on level floor; on slopes only arc turns (R >= 1 m) |
| cross_axle_limit | 0.01 | m | Assumption | OPERATING LIMIT (X-001): rigid chassis lifts a wheel above 11.2 mm warp; cross diagonal obstacles > 10 mm at <= 0.2 m/s and square-on |
| step_crossing_max_speed | 0.4 | m/s | **Required** | OPERATING REQUIREMENT (user, 2026-11-08; D-112): steps up to step_height are crossed at <= 0.4 m/s. The Stage 8 vertical factor (4.19) assumes it; above 0.77 m/s a wheel leaves the edge and n_z reaches 9.8. Also a drive condition (user, 2026-11-14; D-117): at the 0.5 m/s smoother cap the shaft (1.38) and 6202 (s0 1.47) fall below 1.5 |
| tyre_radial_stiffness_max | 49.0 | kN/m | **Required** | PROCUREMENT REQUIREMENT (user, 2026-11-14; D-117): radial stiffness of the selected tyre at the design wheel load, from its datasheet or a test. The Stage 8 drive checks (shaft, 6202 in LC2) pass only up to 49.6 kN/m; the design assumption is drivetrain.tyre_radial_stiffness (40 kN/m) |

## 3. Operating environment

| ID | Value | Unit | Kind | Note |
|---|---|---|---|---|
| gravity | 9.81 | m/s^2 | Assumption |  |
| surface | sealed concrete / steel grating, dry or damp |  | Assumption |  |
| rolling_resistance_coeff | 0.03 | - | Assumption | Solid/semi-pneumatic rubber on concrete 0.015-0.03; upper bound used |
| longitudinal_friction_coeff | 0.7 | - | Assumption | Rubber on dry concrete 0.7-0.9; damp ~0.6 |
| lateral_friction_coeff | 0.5 | - | Assumption | Effective lateral resistance during skid turning |
| temperature_range_c | 0 to 40 | degC | Assumption |  |
| ingress_target | IP54 |  | Assumption |  |
| hazardous_area_rating | none |  | Assumption | Not ATEX/IECEx rated - stated limitation |

## 4. Resulting design baseline (Stage 1)

| Parameter | Value | Basis |
|---|---|---|
| Design mass | 45.7 kg | mass budget, 15% growth margin |
| Drive | 4wd_skid_steer, 4 driven wheels | architecture trade |
| Wheel | Ø200 × 60 mm | step climbing on damp floor |
| Track / wheelbase | 480 / 420 mm | width limit, skid-steer L/B |
| Overall W × L | 540 × 700 mm | envelope |
| Ground clearance | 65 mm | requirement |
| Motor | 24 V brushless DC, ~100 W, 25:1 | point-turn torque |
| Battery | LiFePO4 25.6 V 10 Ah | 2 h + 25 % reserve, aged |
| CG height (estimate) | 236 mm | mass items at reference heights |
| Camera axis | 1.00 m | pipe-rack lower tier |

## 5. Safety assumptions
- Collision Monitor and bumpers stop the robot before contact; maximum speed near people is limited in the Nav2 configuration.
- Emergency braking at 1 m/s² is stable on the design slope (see the Stage 1 report).
- LiFePO4 chemistry, a BMS with overcurrent and temperature protection, and a fused main bus.
- Hardware e-stop and remote stop over the network (simulated as a ROS topic).

## 6. Verification
Each requirement is verified by calculation (`calculations/`, Stage 1), CAD measurement (Stage 3–4), or simulation test (Stage 2, 5–7). Results are traced in `calculations/results/` and `results/`.
