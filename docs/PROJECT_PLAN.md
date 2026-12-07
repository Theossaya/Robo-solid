# Autonomous Robotic Inspection Platform — Final Plan (Draft v1)

*Drafted 2026-10-16. Supersedes the 32-phase outline. Verified against this machine and current tool docs; see §9.*

## 1. Goal

A simulated, agent-built inspection rover for industrial (oil & gas) facilities. It patrols a mapped plant area, stops at named inspection points, aims a pan/tilt RGB + thermal head at assets, runs corrosion detection, and logs geolocated results. Deliverables: SolidWorks CAD, sizing calculations, ROS 2 packages, Gazebo simulation, test report, portfolio write-up.

**Hard rule:** nothing simulated is ever described as physically demonstrated. The final report is generated only from recorded results (`results/`, rosbags, test logs).

## 2. Verified environment (this machine)

| Item | Found | Consequence |
|---|---|---|
| OS | Windows 11 Home | SolidWorks native; ROS runs in WSL2 |
| SolidWorks | 2026 SP0, installed 2026-10-15, Premium-level licence entries incl. Simulation, Motion, Flow | FEA + motion checks possible; Simulation/Motion add-ins **not yet enabled** |
| WSL | WSL 2.5.10, WSLg present, `Ubuntu-24.04` (stopped), **no ROS, no Gazebo** | Install ROS 2 Jazzy + Gazebo Harmonic |
| CPU / RAM | i7-11370H (4C/8T), 15.7 GB; WSL default cap ≈ 7 GB | Don't run SolidWorks and Gazebo heavily at once; raise WSL to 9–10 GB |
| GPU | Intel Iris Xe (integrated) | Gazebo under WSLg is unofficial on iGPU → keep worlds light, run server headless, Isaac Sim ruled out (needs NVIDIA RTX) |
| Disk | ~72 GB free on C: | Enough (ROS+Gazebo ≈ 6–8 GB); keep datasets small |
| Python / Git / gh / Docker | 3.12.6 / 2.46 / 2.96 / Docker Desktop 4.44 | Windows-side CAD scripting and CI ready |

## 3. Final toolchain (with changes from the outline)

| Area | Choice | Change vs outline & why |
|---|---|---|
| ROS distro | **ROS 2 Jazzy** on Ubuntu 24.04 (LTS to May 2029) | Lyrical (May 2026) is Tier 1 only on Ubuntu 26.04 and pairs with the newer Gazebo Jetty; Jazzy+Harmonic is the best-tested pairing and every exporter/tool below is tested on it |
| Simulator | **Gazebo Harmonic** + `gz_ros2_control` + `ros_gz_bridge` | Same; Gazebo Classic doesn't exist on Jazzy |
| Single source of truth | **`config/robot_params.yaml`** → generates SolidWorks equation file, Xacro properties, controller/Nav2 params, calc inputs | New. Replaces "agent please keep things consistent" with a checked pipeline |
| CAD automation | **Version-controlled Python (pywin32) scripts against the SolidWorks API** in `cad/scripts/`, plus **HarrierPigeon SolidWorks MCP** for interactive inspection (labelled screenshots, mass props, interference) | The MCP is real but very new (5 commits, Jul–Aug 2026, tested on SW 2025, **no sheet-metal tools**). Scripts fill gaps (sheet metal, Simulation API) and make the CAD reproducible |
| CAD ↔ params | SolidWorks **equations linked to an external file** (`cad/params/equations.txt`, generated from YAML) | New. Change YAML → rebuild → CAD updates |
| CAD → ROS | **Generated Xacro** (from YAML) + per-link STL/DAE meshes and mass properties exported by script | Exporters checked: classic `sw_urdf_exporter` (tested to SW 2018, ROS 1), SW2GZ (Jazzy-ready but "still early", 4 stars, SW version unstated). Use SW2GZ only as an optional cross-check |
| Drive control | `diff_drive_controller`, 2 joints per side (`left_wheel_names` list), `TwistStamped` input | Same; skid-steer handled by calibrating `wheel_separation_multiplier` (documented param) |
| State estimation | **`robot_localization` EKF** (wheel odom + IMU) | New. Skid-steer odometry yaw is poor; the IMU fixes heading |
| SLAM | SLAM Toolbox (mapping, then localization mode) | Same |
| Navigation | Nav2: Smac 2D / NavFn planner, **Regulated Pure Pursuit** first (MPPI as upgrade), **Collision Monitor**, **Docking Server** for return-to-home dock | Docking + Collision Monitor added (both in Jazzy); Route Server available in Jazzy but optional |
| Mission logic | Python **`nav2_simple_commander`** + explicit state machine | Simpler than a custom BT; exactly the outline's state list |
| Perception | User's existing corrosion model; fallback **YOLO11-seg** trained on open datasets, **exported to OpenVINO** for fast CPU/iGPU inference | OpenVINO is new: no NVIDIA GPU here. Note Ultralytics is AGPL-3.0 |
| Thermal | Gazebo `type="thermal"` sensor + `Thermal` system (needs ogre2) | Verified in gz-sim8 examples; ogre2 on WSLg iGPU is the main risk → thermal is a stretch item |
| Data / viz | rosbag2 (MCAP), RViz2, Foxglove for demo playback | New, makes demo videos reproducible |
| Agent ↔ ROS | The agent runs `wsl -d Ubuntu-24.04 -- bash -lc "..."` directly; `ros-mcp-server` (rosbridge) optional | Direct shell is simpler and enough |
| FEA | SolidWorks Simulation static studies, scripted through the Simulation (cosworks) API where stable; hand-calc cross-checks in Python | Raises the agent share from 40–60%; human still checks boundary conditions |
| CI | GitHub Actions, `ros:jazzy` container: colcon build, unit tests, URDF check, param-consistency test | New. Sim tests stay local (too heavy for CI) |

## 4. Repository layout

```text
Robo-solid/
├── config/robot_params.yaml       # SINGLE SOURCE OF TRUTH
├── tools/gen_params.py            # YAML → equations.txt, xacro props, yaml for controllers/nav2
├── docs/  requirements.md  architecture.md  decisions.md  PROJECT_PLAN.md
├── calculations/  drivetrain.py  battery.py  stability.py  mast_fea_handcalc.py  tests/
├── cad/
│   ├── params/equations.txt       # generated
│   ├── scripts/                   # pywin32 SolidWorks build/export/simulation scripts
│   ├── parts/  assemblies/  exports/{meshes,step,screenshots,massprops.json}
├── ros2_ws/src/
│   ├── rover_description/   # xacro, meshes, gz sensors
│   ├── rover_gazebo/        # worlds, models, launch
│   ├── rover_control/       # ros2_control yaml, pan/tilt
│   ├── rover_localization/  # EKF
│   ├── rover_navigation/    # slam, nav2, maps, docking
│   ├── rover_perception/    # capture + inference nodes
│   ├── rover_mission/       # state machine, mission yaml, report generator
│   └── rover_bringup/       # top-level launch
├── perception/  training/  models/   # model weights not committed (gitignored, DVC/LFS optional)
├── results/                          # recorded runs only; the report reads from here
└── portfolio/
```

## 5. Stages

**MVP = Stages 0–7.** Stages 8–9 are extensions. Each stage ends at a **gate** that must pass before moving on.

### Stage 0 — Environment (agent, ~1 session)
- Write `.wslconfig` (memory=10GB, swap=8GB); install ROS 2 Jazzy desktop, Gazebo Harmonic (`ros-jazzy-ros-gz`), `ros2_control`, `gz_ros2_control`, Nav2, SLAM Toolbox, robot_localization, colcon, xacro, OpenVINO.
- Smoke tests: `ros2 doctor`; Gazebo shapes world under WSLg; check the renderer is hardware, not llvmpipe; gpu_lidar demo publishes.
- Windows side: venv with pywin32; install HarrierPigeon MCP; enable Simulation + Motion add-ins via API `LoadAddIn`; test script creates/saves/closes a block part.
- **Gate:** all smoke tests logged in `docs/decisions.md`. If ogre2 fails on the iGPU, record the fallback (ogre1 / headless server + RViz only; thermal descoped).

### Stage 1 — Requirements, sizing, architecture (agent ~95%)
- `requirements.md`: required values vs. assumptions, clearly tagged. Starting targets: 12–15 kg payload, 1.0 m/s max / 0.3–0.5 m/s inspection, 10° slope, ~150 mm wheels, 60–80 mm clearance, width < 600 mm, 2 h runtime + 25% reserve, pan ±170° (cable-wrap; ±180° would need a slip ring), tilt −45/+90°.
- `drivetrain.py`: slope + rolling + acceleration **+ skid-steer turning resistance** (lateral friction moment, usually the sizing case), 3 wheel diameters compared, gear ratio, motor power, margin.
- `battery.py`: power budget including turning duty → capacity → battery mass fed back into mass estimate (iterate to convergence).
- `stability.py`: CG vs. support polygon, static 10° longitudinal/lateral + braking case (filled with CAD values later).
- Architecture trade (rigid 4WD / rocker-bogie / passive compliance) → recommend skid-steer with slight compliance.
- All outputs written into `robot_params.yaml`; pytest checks the physics with hand-worked examples.
- **Gate (HUMAN):** approve requirements, sizing and architecture.

### Stage 2 — Box-model robot in simulation (agent ~95%, parallel with Stage 3)
- Xacro generated from YAML using primitives only; `check_urdf`; RViz render.
- ros2_control + diff_drive (2 wheels/side) in Gazebo; LiDAR + IMU + RGB camera; bridge topics.
- Drive tests: forward/back/spin/arc/stop. Measure commanded vs. actual, calibrate `wheel_separation_multiplier`, tune wheel friction (mu1/mu2) so skid-steer turning doesn't jitter; record why.
- EKF fusing odom + IMU.
- **Gate:** automated test shows 2 m forward within 5% and 90° turn within 5° (EKF yaw); TF tree clean.

### Stage 3 — CAD (agent ~70%, human review)
- 3a Master layout part: wheel centres, envelopes (battery, electronics, payload deck, mast), all driven by `equations.txt`. Screenshots (top/front/iso) + dimension check script.
- 3b Chassis: aluminium sheet metal (API script; manual fallback if a feature fails), access panel, battery bay with removal path, electronics tray, drive mounts, sensor mounts.
- 3c Drive module subassembly (motor, gearbox envelope, shaft, bearings, hub, wheel, fasteners), inserted ×4 and mated.
- 3d Pan/tilt mast + sensor plates (vendor STEP or simplified envelopes for LiDAR, cameras, IMU).
- 3e Audit script: envelope, clearance, symmetry, mass/CG, interference (static + swept pan/tilt via configurations at angle steps), LiDAR FOV check; **report issues first, fix only approved ones**.
- 3f Export: per-link meshes in link frames, `massprops.json`, STEP.
- **Gate (HUMAN):** review screenshot set + audit report.

### Stage 4 — Swap CAD into the robot model (agent ~95%)
- Xacro uses CAD meshes for visuals, primitives for collisions, CAD inertials.
- Consistency test (pytest + CI): YAML ↔ Xacro ↔ `massprops.json` ↔ controller params agree within tolerance.
- Re-run Stage 2 tests on the CAD robot; run `stability.py` with real CG.
- **Gate:** all tests green; rollover margins positive.

### Stage 5 — World, mapping, navigation (agent ~90%)
- Light industrial world: corridor, two pipe racks, vessels, pump/valve proxies, dead-end, open bay, 5 inspection stations, home dock. Pipe sections textured with real corrosion photos (clean / light / moderate / heavy).
- SLAM Toolbox mapping run (scripted teleop path) → save map → localization.
- Nav2 with real footprint, conservative inflation, RPP controller, Collision Monitor, Docking Server.
- **Gate:** reach all 5 waypoints 10/10 runs; blocked-path test recovers or fails gracefully.

### Stage 6 — Pan/tilt + perception (agent ~90%)
- Pan/tilt as position-controlled joints; service `aim(pan, tilt)` clamped to CAD limits from YAML.
- Perception node: capture → inference → mask/box, area-ratio severity, confidence → JSON record with pose, point ID and asset ID.
- Model: user's existing model if supplied; otherwise YOLO11-seg trained on a CC-BY corrosion dataset, exported to OpenVINO; held-out metrics recorded.
- **Gate:** per-image inference latency and accuracy recorded on held-out real images; sim captures labelled clearly as "image-replay on simulated assets".

### Stage 7 — Mission, faults, tests, report (agent ~95%)
- State machine: IDLE → NAVIGATE → ALIGN → SCAN → ANALYSE → LOG → NEXT → RETURN_HOME/DOCK.
- Faults: nav fails twice → mark inaccessible, continue; perception fails → retry once; simulated battery < threshold → abort and dock; inspection timeout.
- Test suite (geometry, control, nav, inspection, faults) + rosbag of full mission + Foxglove/Gazebo video.
- Report generated from `results/` only, with a limitations section (simulation only; no ATEX/IECEx hazardous-area rating; sim-to-real gap; skid-steer slip model).
- **Gate (HUMAN):** final review.

### Stage 8 — FEA & engineering verification (extension; agent ~65%)
- Scripted static studies: chassis (mass × dynamic factor at wheel reactions), mast (camera mass + accel/braking), motor mounts (reaction torque). Python hand-calcs cross-check each.
- Mesh convergence on the critical study; iterate CAD if needed (via YAML).
- **Gate (HUMAN):** boundary conditions, mesh and results sign-off.

### Stage 9 — Condition-monitoring extension (optional)
- Pump inspection point: simulated vibration sample → existing predictive-maintenance model → health status in the same record format.

## 6. Risks & mitigations

| Risk | Mitigation |
|---|---|
| Gazebo/ogre2 slow or broken on Iris Xe under WSLg | Light worlds, headless server + RViz, gpu_lidar sample-count limits; thermal optional; last resort: dual-boot Ubuntu |
| SolidWorks MCP immature / missing features | Scripts first; MCP used for inspection; manual fallback per feature, logged |
| 16 GB RAM shared by SolidWorks + WSL | Work in CAD stages and sim stages separately; close SolidWorks during long sims |
| Skid-steer sim jitter / odometry drift | Friction tuning, calibrated separation multiplier, EKF with IMU |
| Corrosion model fails on rendered textures | Real-photo textures; accuracy claims only from held-out real images |
| Licence / AGPL (Ultralytics) | Keep repo public-compatible or swap to an Apache-licensed model (e.g., torchvision Mask R-CNN) |

## 7. Project rules
1. `config/robot_params.yaml` is the only place dimensions live; regenerate, never hand-edit generated files.
2. Every geometry change reruns the consistency test.
3. Major assumptions → `docs/decisions.md` (date, decision, reason, alternatives).
4. Test each node alone before integrating it.
5. Never claim physical performance from simulation; reports cite `results/` only.
6. CAD audits report issues first; fixes need approval.
7. Commit after each passing gate.
8. Clearly separate required values from engineering assumptions in requirements and calculations.

## 8. What stays manual (minimised)

**One-time setup (≈1 hour total)**
1. **Type your WSL sudo password** when the agent runs the ROS install. The agent cannot enter passwords. Alternative: you grant passwordless `apt` for your user once.
2. **Sign in to SolidWorks** (Login Manager / online licence) and keep it open during CAD stages.
3. **Approve** the MCP installer script and the GitHub repo creation/push.

**Decision gates (≈15–30 min each, 5 total)**
4. Approve requirements, sizing and architecture (Stage 1).
5. Review the CAD screenshot set and audit report; approve fixes (Stage 3).
6. Final mission review and report sign-off (Stage 7).
7. FEA boundary conditions and results sign-off (Stage 8).

**Inputs only you have**
8. Your existing corrosion model (weights + preprocessing) and vibration model, or OK to train a new one and use a given dataset licence.

**Likely-but-not-certain manual work**
9. Sheet-metal or mate features the API/MCP can't create reliably. Expect a few hours of hands-on SolidWorks.
10. Watching for visual oddities in sim/CAD that tests don't catch.

Everything else (calculations, CAD scripting, exports, URDF, ROS packages, sim worlds, tuning, tests, CI, report drafting) is agent work.

## 9. Verification log

| Claim in original outline | Status |
|---|---|
| HarrierPigeon MCP creates parts/assemblies, mates, mass props, interference, labelled screenshots | **Confirmed**, but no sheet metal, no motion study, 5 commits, tested on SW 2025 (not 2026) |
| diff_drive_controller takes velocity, publishes odom, has limits + timeout | **Confirmed**; input is `TwistStamped`; wheel-name arrays allow 2/side; skid-steer not documented → calibrate |
| Jazzy supported; Kilted latest | **Outdated**: Lyrical Luth (May 2026) exists, but it targets Ubuntu 26.04 + Gazebo Jetty. Jazzy remains the right choice here |
| SLAM Toolbox with Nav2 | Confirmed (Nav2 Jazzy tutorial) |
| Nav2 BT-based, modular | Confirmed; Docking Server and Route Server also exist in Jazzy |
| Thermal camera in Gazebo | Confirmed: `type="thermal"` + `Thermal` system, ogre2 required |
| "SolidWorks modelling 85–95% AI" | **Too optimistic** → ~70% |
| "FEA 40–60% AI" | Can rise to ~65% via the Simulation API, with human sign-off |
| Corrosion datasets available | Confirmed: e.g., Corroded Pipelines (CC BY 4.0, 2025), Roboflow pipe-corrosion sets |

Sources: [HarrierPigeon MCP](https://github.com/HarrierPigeon/Solidworks-MCP-Server) · [SW2GZ](https://github.com/Aryan01b/SW2GZ) · [sw_urdf_exporter](https://mirror.umd.edu/roswiki/sw_urdf_exporter.html) · [diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html) · [Lyrical platforms](https://docs.ros.org/en/lyrical/Releases/lyrical/supported-platforms.html) · [Gazebo WSLg](https://discourse.openrobotics.org/t/wslg-with-gpu-support-available-on-latest-version-of-gazebo-garden-and-harmonic/48128) · [gz thermal example](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/thermal_camera.sdf) · [Nav2 Docking](https://api.nav2.org/nav2-jazzy/html/md_nav2_docking_README.html) · [nav2_route Jazzy](https://docs.ros.org/en/jazzy/p/nav2_route) · [SW Simulation API](https://www.engineersrule.com/hack-a-simulation-using-the-solidworks-api/) · [Corroded Pipelines dataset](https://asren-aggregator.asren.net/Record/Manara_e9a10cd79fa4c8de979e59ebafbb875b)
