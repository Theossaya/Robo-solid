#!/usr/bin/env bash
# Isolated blocked-goal test of the rover BT + direction-aware stop zone (D-098). Nav stack without cameras.
# Output: results/stage7/blocked_goal_test.json, log results/stage7/sim_blocked_goal_test.log
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage7
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_blocked_goal_test.log 2>&1 &
SIM=$!
sleep 60
timeout 14400 ros2 run rover_navigation blocked_goal_test.py 2>&1 | tee $OUT/blocked_goal_test_stdout.txt | grep --line-buffered -E "^[ABCD] |BLOCKED GOAL|Traceback|Error"
kill -INT $SIM 2>/dev/null; sleep 15; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo BLOCKED_GOAL_SCRIPT_DONE
