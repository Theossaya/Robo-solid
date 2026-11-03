#!/usr/bin/env bash
# Stop the Stage 7 mission chain and any running sim (run from a file: `pkill -f` inside `bash -c "..."` matches itself).
pkill -f run_stage7_faults.sh
pkill -f run_full_mission.sh
pkill -f run_final_regression.sh
pkill -f run_keepout_test.sh
pkill -f run_blocked_goal_test.sh
pkill -f run_mission.sh
pkill -INT -f keepout_test.py
pkill -INT -f blocked_goal_test.py
pkill -INT -f "ros2 launch rover_navigation"
pkill -INT -f "ros2 launch rover_mission"
sleep 20
bash /mnt/c/Users/Blue/Robo-solid/tools/wsl/clean_sim.sh >/dev/null 2>&1
pkill -9 -f "gz sim"
sleep 2
ps -eo pid,args | grep -E "gz sim|ros2 launch|run_full|run_stage7|run_final|_test.py" | grep -v grep || echo "no sim processes"
