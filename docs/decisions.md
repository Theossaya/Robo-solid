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
