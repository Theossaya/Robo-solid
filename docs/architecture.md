# System Architecture — Autonomous Inspection Rover

*Stage 1 draft. Numbers live in `config/robot_params.yaml`; sizing evidence is in `calculations/results/stage1_report.md`.*

## 1. Mechanical architecture

**Recommended baseline: Option A, a rigid 4WD skid-steer chassis with semi-pneumatic tyres. Drive-module mounts are designed so elastomer isolators (Option C) can be added without rework.**

| Option | Score | Summary |
|---|---:|---|
| A. Rigid 4WD skid-steer | 4.00 | Simplest to build, model and simulate |
| C. 4WD skid-steer + passive compliance | 3.95 | Keeps all four wheels loaded on uneven floors and gratings |
| B. Rocker-bogie | 2.45 | Overkill for plant floors; heavy CAD/URDF/sim cost |

The weighted trade puts A and C within scoring uncertainty, and A wins in 12 of 14 weight-sensitivity variants. C's only real advantage is wheel load-sharing on uneven floors. The semi-pneumatic tyres already give part of that, so the elastomer isolators are kept as a provision and not added to the baseline. The issue to verify in Stage 2 simulation is wheel unloading on a ±10 mm uneven floor patch and its effect on odometry. If it matters, switch the mounts to C.

```text
            ┌──────── inspection head (pan ±170°, tilt −45/+90°): RGB + thermal + light
            │
          mast (pan axis 0.62 m above deck)
            │
 ┌──────────┴──────────────── deck / removable top panel ───────────┐
 │  LiDAR (front, clear 270° FOV)        electronics tray            │
 │  battery bay (low, removable from rear)   IMU near centre         │
 └──[drive module]──────────────────────────────────[drive module]──┘
     motor + 25:1 planetary → shaft → bearings → hub → Ø200 wheel   (×4)
```

Sizing results (Stage 1):
- **Point turns, not slopes, size the motors.** The skid-steer lateral friction moment needs about 2.3× the per-wheel force of a 10° climb.
- **Wheel Ø200 mm** is the smallest candidate that climbs a 40 mm step on damp concrete with a 15% margin.
- Hotel loads (computer, sensors, networking) use about 80% of the energy. The drivetrain uses about 20%.
- Static tip margins exceed 30° on the 10° design slope, and the robot slides before it can tip.

## 2. Software architecture (ROS 2 Jazzy)

```text
 Gazebo Harmonic ──ros_gz_bridge──┐
   (world, LiDAR, IMU, RGB,       │
    thermal, wheel joints)        ▼
                     gz_ros2_control ── diff_drive_controller (2 joints/side) ──► /odom (wheel)
                                    └── pan/tilt position controllers
 IMU + wheel odom ──► robot_localization EKF ──► odom→base_link
 LiDAR ──► SLAM Toolbox (mapping / localization) ──► map→odom
 Nav2: planner · RPP controller · costmaps · Collision Monitor · Docking Server
 rover_mission (state machine, nav2_simple_commander)
      IDLE→NAVIGATE→ALIGN→SCAN→ANALYSE→LOG→NEXT→RETURN_HOME/DOCK
 rover_perception: capture → corrosion model (OpenVINO) → severity → JSON record
 rosbag2 (MCAP) + Foxglove/RViz for recording and demo playback
```

| Package | Responsibility |
|---|---|
| rover_description | Xacro generated from `robot_params.yaml`, CAD meshes, sensor definitions |
| rover_gazebo | Worlds, models, spawn/launch |
| rover_control | ros2_control config, pan/tilt aim service (clamped to CAD limits) |
| rover_localization | EKF config |
| rover_navigation | SLAM, Nav2, maps, docking |
| rover_perception | Image capture, inference, severity, records |
| rover_mission | Mission state machine, fault handling, report generation |
| rover_bringup | Top-level launch files |

## 3. Data flow: parameters

```text
config/robot_params.yaml ──► calculations/ (sizing, checks, this report)
                        └──► tools/gen_params.py ──► cad/params/equations.txt ──► SolidWorks (linked equations)
                                                  └──► xacro properties, controller & Nav2 YAML
SolidWorks ──► cad/exports/{meshes, massprops.json} ──► consistency test ◄── xacro
```
