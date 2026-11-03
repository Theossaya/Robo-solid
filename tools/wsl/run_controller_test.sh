#!/usr/bin/env bash
# Isolated controller test in open floor (D-101). Nav stack without cameras.
# Output: results/stage7/controller_test.json, log results/stage7/sim_controller_test.log
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage7
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_controller_test.log 2>&1 &
SIM=$!
sleep 60
timeout 3600 ros2 run rover_navigation controller_test.py 2>&1 | grep --line-buffered -E "^(straight|offset|turn|back)|CONTROLLER TEST|Traceback|Error"
kill -INT $SIM 2>/dev/null; sleep 15; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo CONTROLLER_SCRIPT_DONE
