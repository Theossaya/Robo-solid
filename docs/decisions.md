# Engineering Decisions Log

| # | Date | Decision | Reason | Alternatives considered |
|---|---|---|---|---|
| D-001 | 2026-10-16 | ROS 2 Jazzy + Gazebo Harmonic on WSL2 Ubuntu 24.04 | Tier 1 on 24.04, supported until May 2029, best-tested pairing for every tool in this plan | Lyrical + Jetty (needs Ubuntu 26.04, newer and less tested); native Windows ROS (poorly supported) |
| D-002 | 2026-10-16 | One parameter file (`config/robot_params.yaml`) feeds CAD, xacro and controller params | Keeps CAD and the robot model numerically consistent, and the consistency can be tested | Agent manually keeping files in sync |
| D-003 | 2026-10-16 | CAD built with version-controlled pywin32 scripts; MCP used for inspection | MCP is immature and has no sheet-metal tools; scripts can be reproduced | MCP only; manual CAD |
| D-004 | 2026-10-16 | Hand-generated xacro instead of an automatic SolidWorks→URDF exporter | sw_urdf_exporter only targets ROS 1 / SW 2018; SW2GZ is early-stage | SW2GZ (kept as an optional cross-check) |

## Stage 0 environment log
*(filled in by smoke tests)*
