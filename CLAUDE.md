# Robo-solid — Autonomous Robotic Inspection Platform

Simulated inspection rover for industrial (oil & gas) facilities. The full plan is in `docs/PROJECT_PLAN.md`, and decisions are logged in `docs/decisions.md`.

## Environment
- **Windows side:** SolidWorks 2026 (Premium, incl. Simulation/Motion), Python 3.12, venv at `.venv/` (pywin32). CAD scripts live in `cad/scripts/` and run with `.venv\Scripts\python`.
- **Linux side:** WSL2 distro `Ubuntu-24.04`, ROS 2 Jazzy + Gazebo Harmonic. `~/.bashrc` is skipped in non-interactive shells, so always source `tools/wsl/env.sh` (ROS, workspace, `GALLIUM_DRIVER=d3d12` for the Iris Xe GPU):
  `wsl -d Ubuntu-24.04 -- bash -c "source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh && <cmd>"`
  From Git Bash, prefix with `MSYS_NO_PATHCONV=1` so `/mnt/c/...` paths aren't rewritten. Put multi-step WSL work in a script under `tools/wsl/` rather than inline (PowerShell mangles nested quoting).
  From WSL, the repo is at `/mnt/c/Users/Blue/Robo-solid`. The ROS workspace is `~/rover_ws` (its `src` symlinks to `ros2_ws/src`). Build with `tools/wsl/build.sh`; colcon is slow on `/mnt/c`.
- **Key commands:** `python tools/gen_params.py` (regenerate from YAML), `python -m calculations.run_all` (sizing report), `tools/wsl/stage2_suite.sh` (drive tests), `ros2 launch rover_bringup sim.launch.py [gui:=true rviz:=true cameras:=false]`.
- **Simulation speed:** about 0.45× real time headless without cameras, 0.25× with cameras. Tests run on sim time, so results are valid, just slower.
- **Long sim jobs (> ~20 min, e.g. the Stage 5 gate):** start them from PowerShell with `Start-Process wsl.exe ... -WindowStyle Hidden` and log to a file. WSL stops the distro when its last `wsl.exe` client exits, so a job started as a child of the agent session dies with the session. Nav2 missions: `tools/wsl/run_mission.sh <label> [--runs N --block --dock --dock-cycles N]`.
- **Machine limits:** 16 GB RAM and an Intel Iris Xe iGPU. Don't run heavy SolidWorks work and Gazebo at the same time. Keep Gazebo worlds lightweight.
- **Line endings:** files edited from Windows Python must be written with `newline="
"` (or `write_bytes`); CRLF breaks shebangs in WSL. `tools/wsl/build.sh` normalises `ros2_ws/src` before every build.
- **SolidWorks scripting:** run CAD scripts through `cad/scripts/run_sw.ps1` (watchdog for modal dialogs and timeouts). Full rebuild: `cad/scripts/rebuild_all.ps1` (all parts → assembly → `check_part.py all` → `audit_cad.py`). SolidWorks leaked memory and went down after several hours of scripted builds (2026-10-17). Before a long rebuild, ask the user to save and close their own SolidWorks documents.

## Rules
1. `config/robot_params.yaml` is the **only** place dimensions and masses live. Generated files (`cad/params/equations.txt`, xacro property files, controller/Nav2 params) come from `tools/gen_params.py`. Never hand-edit them.
   Since Stage 4 the URDF's **mass properties and visual meshes come from the CAD**: `cad/scripts/export_urdf_links.py` writes `cad/exports/urdf_links.json` and `ros2_ws/src/rover_description/meshes/*.stl`, and `gen_params.py` reads them. After any CAD change: `cad/scripts/rebuild_all.ps1` (it includes the export), then `gen_params.py`, then the ROS tests. Budget masses in the YAML remain the Stage 1 design budget.
2. Any geometry change reruns the consistency tests (`colcon test rover_description`: YAML ↔ xacro ↔ `cad/exports/mass_properties.json` / `urdf_links.json` ↔ controller params).
3. Record major engineering assumptions and decisions in `docs/decisions.md` (date, decision, reason, alternatives).
4. Test every ROS node on its own before integrating it into the full robot.
5. Never claim physical performance that has only been simulated. Reports cite only recorded data in `results/`.
6. CAD audits report issues first. Fixes are applied only after the user approves them.
7. Clearly separate required values from engineering assumptions in requirements and calculations.
8. Commit after each passing stage gate. Don't push without asking.
