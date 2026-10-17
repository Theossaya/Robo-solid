# Engineering Decisions Log

| # | Date | Decision | Reason | Alternatives considered |
|---|---|---|---|---|
| D-001 | 2026-10-16 | ROS 2 Jazzy + Gazebo Harmonic on WSL2 Ubuntu 24.04 | Tier 1 on 24.04, supported until May 2029, best-tested pairing for every tool in this plan | Lyrical + Jetty (needs Ubuntu 26.04, newer and less tested); native Windows ROS (poorly supported) |
| D-002 | 2026-10-16 | One parameter file (`config/robot_params.yaml`) feeds CAD, xacro and controller params | Keeps CAD and the robot model numerically consistent, and the consistency can be tested | Agent manually keeping files in sync |
| D-003 | 2026-10-16 | CAD built with version-controlled pywin32 scripts; MCP used for inspection | MCP is immature and has no sheet-metal tools; scripts can be reproduced | MCP only; manual CAD |
| D-004 | 2026-10-16 | Hand-generated xacro instead of an automatic SolidWorks→URDF exporter | sw_urdf_exporter only targets ROS 1 / SW 2018; SW2GZ is early-stage | SW2GZ (kept as an optional cross-check) |

| D-005 | 2026-10-17 | WSLg uses the Intel GPU through Mesa d3d12 (`GALLIUM_DRIVER=d3d12` in `~/.bashrc`) | The default was llvmpipe (CPU). d3d12 gives OpenGL 4.1 on Iris Xe, which is enough for Gazebo ogre2 | Software rendering; dual-boot Ubuntu |
| D-006 | 2026-10-17 | Pin `mcp<2` in the Windows venv | The SolidWorks MCP server uses `Server.list_tools()`, which mcp 2.x removed | Patch the vendor server |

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
