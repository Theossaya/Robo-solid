# Robo-solid — Autonomous Robotic Inspection Platform

Simulated inspection rover for industrial (oil & gas) facilities. The full plan is in `docs/PROJECT_PLAN.md`, and decisions are logged in `docs/decisions.md`.

## Environment
- **Windows side:** SolidWorks 2026 (Premium, incl. Simulation/Motion), Python 3.12, venv at `.venv/` (pywin32). CAD scripts live in `cad/scripts/` and run with `.venv\Scripts\python`.
- **Linux side:** WSL2 distro `Ubuntu-24.04`, ROS 2 Jazzy + Gazebo Harmonic. Run ROS commands with:
  `wsl -d Ubuntu-24.04 -- bash -lc "source /opt/ros/jazzy/setup.bash && <cmd>"`
  From WSL, the repo is at `/mnt/c/Users/Blue/Robo-solid`. Build the ROS workspace in `~/rover_ws` (a symlink to `ros2_ws/src`), not on `/mnt/c`, because colcon is slow there.
- **Machine limits:** 16 GB RAM and an Intel Iris Xe iGPU. Don't run heavy SolidWorks work and Gazebo at the same time. Keep Gazebo worlds lightweight.

## Rules
1. `config/robot_params.yaml` is the **only** place dimensions and masses live. Generated files (`cad/params/equations.txt`, xacro property files, controller/Nav2 params) come from `tools/gen_params.py`. Never hand-edit them.
2. Any geometry change reruns the consistency test (YAML ↔ xacro ↔ `cad/exports/massprops.json` ↔ controller params).
3. Record major engineering assumptions and decisions in `docs/decisions.md` (date, decision, reason, alternatives).
4. Test every ROS node on its own before integrating it into the full robot.
5. Never claim physical performance that has only been simulated. Reports cite only recorded data in `results/`.
6. CAD audits report issues first. Fixes are applied only after the user approves them.
7. Clearly separate required values from engineering assumptions in requirements and calculations.
8. Commit after each passing stage gate. Don't push without asking.
