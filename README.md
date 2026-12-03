# Robo-solid: autonomous inspection rover for industrial plants

A four-wheel inspection rover for oil & gas facilities, carried from requirements to a working robot in simulation. It
patrols a mapped plant, stops at named inspection points, aims a pan/tilt camera head at pipes and equipment, detects
corrosion with a neural network, logs each finding with its location and severity, and returns to its charging dock.

![Rover CAD model (SolidWorks)](cad/exports/screenshots/rover_trimetric.png)

**[Watch a full inspection mission](results/stage7/missions/nominal/mission_video.mp4)** (top-down map with ground
truth vs. localisation, mission state, battery and inspection overlays; rendered from the mission recording).

> **Scope.** This is a digital design and a simulated robot. **Nothing has been built or tested physically**, and every
> performance figure below is a calculation, an analysis or a simulation result. The design is not rated for hazardous
> areas (ATEX/IECEx).

## How it was built

The project was built with an AI coding agent (Claude Code) working under my direction. I set the scope and the
requirements, made the design decisions put to me at each stage gate, and reviewed and approved the human gates
(Stages 1, 3, 7 and 8). The agent wrote the code, the CAD scripts, the calculations and the documents, and ran the
simulations and analyses. Every decision, including mine, is logged with its reason and the alternatives considered in
[`docs/decisions.md`](docs/decisions.md) (D-001 – D-117).

## What's in it

| Stage | What was done | Gate |
|---|---|---|
| 0 Environment | ROS 2 Jazzy, Gazebo Harmonic and Nav2 on WSL2; scripted SolidWorks 2026 on Windows | Passed |
| 1 Requirements and sizing | Required values separated from assumptions; drivetrain, battery and stability sizing in Python | Approved |
| 2 Box model in simulation | Skid-steer robot with LiDAR, IMU and cameras; drive tests against Gazebo ground truth | Passed |
| 3 CAD | Parametric SolidWorks model built entirely by script from one parameter file; scripted design audit | Approved |
| 4 CAD into the robot model | URDF masses, inertias and meshes exported from the CAD and checked against it | Passed |
| 5 World, mapping, navigation | Industrial plant world, SLAM map, Nav2 navigation, LiDAR-based docking | Passed |
| 6 Pan/tilt and perception | Aim service; corrosion segmentation (DeepLabV3-MobileNetV3, OpenVINO) | Passed |
| 7 Missions and faults | Mission state machine, fault handling, final regression and report | Approved |
| 8 FEA and verification | SolidWorks Simulation studies with hand-calculation cross-checks; three design revisions | Approved |

## Headline results

Each value links to the recorded file it comes from.

| Area | Result | Source |
|---|---|---|
| Full mission | 5/5 points inspected, home reached, docked with charging contact (237 s sim time, 54 m path) | [`results/stage7/missions/nominal/`](results/stage7/missions/nominal/) |
| Stage 7 test suite | 24 pass, 0 fail, 9 accepted limitations (listed below) | [`results/stage7/test_suite.json`](results/stage7/test_suite.json), [`docs/final_report.md`](docs/final_report.md) |
| Fault handling | Perception failures, an inspection timeout, a blocked corridor and a low battery are each handled; the robot returns home every time | [`docs/final_report.md`](docs/final_report.md) |
| Navigation | 10/10 gate missions with every leg succeeded; 2/2 final regression missions | [`results/stage5/mission_gate.json`](results/stage5/mission_gate.json), [`results/stage5/mission_final_reval.json`](results/stage5/mission_final_reval.json) |
| Drive accuracy | 2 m straight +0.36 %, 90° turn +0.33° vs ground truth; 8/8 drive tests, including a 10° ramp and 30 mm cross-axle plates | [`results/stage4/`](results/stage4/), [`results/stage8/regression/summary.md`](results/stage8/regression/summary.md) |
| CAD → robot model | URDF mass within 3 × 10⁻⁷ relative of the CAD, CG within 1.7 × 10⁻⁵ mm | [`results/stage4/consistency_metrics.json`](results/stage4/consistency_metrics.json) |
| Corrosion detection (58 held-out **real** photos) | Corrosion IoU 0.545 (usable); severity mIoU 0.25 (indicative only); 31 ms median on CPU | [`results/stage6/eval_test.json`](results/stage6/eval_test.json) |
| Structure (FEA) | Every converged result has a factor of safety ≥ 1.5 on yield (lowest 4.2); the mast doubler cut camera-mast tilt under a step landing from 0.89° to 0.23° | [`docs/stage8_gate.md`](docs/stage8_gate.md), [`results/stage8/summary.json`](results/stage8/summary.json) |
| Consistency tests | 41/41 (parameter file ↔ CAD exports ↔ URDF ↔ controller parameters, mission logic) | [`results/stage8/unit_tests_rev2.json`](results/stage8/unit_tests_rev2.json) |

## Design at a glance

| | |
|---|---|
| Layout | Rigid 4WD skid-steer, 200 mm semi-pneumatic wheels, 24 V BLDC gearmotors (25:1) |
| Envelope | 720 × 540 × 1045 mm (camera axis at 1.00 m) |
| Mass | 29.6 kg empty (CAD); designed for 15 kg of payload capacity |
| Speed | 1.0 m/s maximum, 0.4 m/s inspection; 10° slopes, 40 mm steps |
| Energy | LiFePO4 8S 10 Ah (256 Wh); 63 W average; 2 h runtime with a 25 % reserve (sizing) |
| Sensors | 2D LiDAR, IMU, wheel odometry, pan/tilt RGB + thermal head, ultrasonic bumpers |
| Software | ROS 2 Jazzy, Gazebo Harmonic, Nav2 (NavFn + Regulated Pure Pursuit), robot_localization EKF, AMCL, SLAM Toolbox, OpenVINO |

## How it fits together

One YAML file holds every dimension and mass. The CAD, the robot model and the controller and navigation parameters are
all generated from it, and tests check that they agree.

```mermaid
flowchart LR
    Y["config/robot_params.yaml<br/>(single source of truth)"] --> G[tools/gen_params.py]
    Y --> C["calculations/<br/>sizing, structures"]
    G --> CAD["SolidWorks CAD<br/>cad/scripts (pywin32)"]
    G --> P["controller, Nav2,<br/>xacro parameters"]
    CAD --> E["STEP, mass properties,<br/>meshes, inertias"]
    E --> U[URDF]
    P --> U
    CAD --> F["FEA models<br/>(SolidWorks Simulation)"]
    C --> F
    U --> S
    subgraph S [Simulation: ROS 2 + Gazebo]
        direction LR
        SEN["LiDAR, IMU,<br/>camera, odometry"] --> LOC["EKF + AMCL"]
        LOC --> NAV["Nav2 + docking"]
        NAV --> MIS["Mission executive<br/>(state machine)"]
        MIS --> AIM["Pan/tilt aim"]
        AIM --> PER["Corrosion<br/>segmentation"]
        PER --> REC["Inspection records<br/>+ report"]
    end
```

**Mission executive:** IDLE → NAVIGATE → ALIGN → SCAN → ANALYSE → LOG → NEXT → RETURN_HOME → DOCK, with retries,
per-point time budgets, a battery abort and a preflight check of the bring-up.

## Limitations

- **Simulation only.** Idealised sensors, a mostly flat floor and a static world. Real sensor noise, lighting, wet floors,
  people and moving equipment are not modelled.
- **Skid-steer turning.** Gazebo pivots the robot about its rear axle; a real skid-steer slips on all four wheels.
  Large final turns can drift out of the goal tolerance (D-107).
- **Docking.** End-of-mission pad contact in 3 of 5 runs; a miss leaves the robot stopped at the dock, without contact
  (D-085).
- **Narrow gaps.** The planner treats the robot as a circle, so turn-limited passages are closed with keepout zones
  derived from the map (D-105). A gap made by a temporary obstacle is not covered; there the robot stops without
  contact.
- **Perception.** Trained on small public datasets with many stock photographs. The corrosion mask is usable, but the
  severity grade is indicative only, and nothing is known about field performance.
- **Structure.** Bolted joints are modelled as bonded; peaks at bonded contact edges and weld corners are not resolved
  by the mesh. Open requirements before any build: gearmotor rating, shaft steel, tyre stiffness ≤ 49 kN/m, steps
  crossed at ≤ 0.4 m/s, weld sizing (D-112 – D-117).

The full list, with the test behind each item, is in [`docs/final_report.md`](docs/final_report.md) and
[`docs/stage8_gate.md`](docs/stage8_gate.md).

## Repository layout

```
config/robot_params.yaml   single source of dimensions, masses and requirements
calculations/              sizing (drivetrain, battery, stability) and structural hand calculations
cad/                       SolidWorks parts and assemblies, build scripts, STEP exports, FEA models
ros2_ws/src/               ROS 2 packages: description, gazebo, control, localization,
                           navigation, perception, mission, bringup, interfaces
perception/                corrosion model training, export and evaluation (data and weights not committed)
tools/                     parameter generation, report generation, WSL run scripts
results/                   recorded runs and analyses, by stage; every reported number comes from here
docs/                      plan, requirements, decision log, stage gates, final report
```

## Running it

**Requirements:** Ubuntu 24.04 (native or WSL2) with ROS 2 Jazzy, Gazebo Harmonic and Nav2. SolidWorks 2026 is
needed only to rebuild the CAD; the STEP exports in [`cad/exports/step/`](cad/exports/step/) open in any CAD tool.

```bash
# build the workspace, then source it
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# consistency and unit tests
colcon test --packages-select rover_description rover_mission && colcon test-result --verbose

# the robot on the drive-test course (headless; add gui:=true rviz:=true to watch)
ros2 launch rover_bringup sim.launch.py

# the plant world with localisation and Nav2 on the saved map
ros2 launch rover_navigation nav.launch.py mode:=amcl

# a full inspection mission (needs the corrosion model, below)
ros2 launch rover_mission mission.launch.py label:=demo
```

The scripts under [`tools/wsl/`](tools/wsl/) wrap these for the drive tests, missions and regressions.

**The corrosion model is not in the repository.** Train it with [`perception/train_seg.py`](perception/train_seg.py) on
the datasets listed in [`perception/DATASETS.md`](perception/DATASETS.md), then export it to OpenVINO with
[`perception/export_eval.py`](perception/export_eval.py). The perception node reads it from
`~/perception_models/corrosion_seg.xml`. Navigation, docking and the drive tests run without it.

**Simulation speed:** on the development laptop (Intel Iris Xe), Gazebo ran at about 0.45× real time without cameras
and 0.25× with them. Tests run on simulation time, so results are unaffected, only slower.

## Documentation

- [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md): the plan, stages and gates
- [`docs/requirements.md`](docs/requirements.md): required values and assumptions, generated from the YAML
- [`docs/decisions.md`](docs/decisions.md): every engineering decision, with reasons and alternatives
- [`docs/final_report.md`](docs/final_report.md): the Stage 7 test report (generated from `results/`)
- [`docs/stage8_gate.md`](docs/stage8_gate.md): FEA and engineering verification
- [`calculations/results/stage1_report.md`](calculations/results/stage1_report.md): sizing report

## Credits

The corrosion model was trained on two datasets from Roboflow Universe, both under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): *Corrosion Detection in Subsea Pipelines* (v3) and *in pipe
corrosion* (v1). Crops of their held-out test photos are used as textures in the simulated plant and appear in the
inspection images. Sources and details: [`perception/DATASETS.md`](perception/DATASETS.md).

## Licence

The code, CAD and documents are released under the [MIT licence](LICENSE). The photo crops used as world textures and shown in inspection images keep their original CC BY 4.0 licence (see Credits).
