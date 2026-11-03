#!/usr/bin/env bash
# Targeted keepout verification (D-105). Nav stack without cameras.
# Output: results/stage7/keepout_test.json, log results/stage7/sim_keepout_test.log
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage7
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_keepout_test.log 2>&1 &
SIM=$!
sleep 60
timeout 14400 ros2 run rover_navigation keepout_test.py 2>&1 | tee $OUT/keepout_test_stdout.txt | grep --line-buffered -E "^(plan|drive)|KEEPOUT TEST|Traceback|Error"
kill -INT $SIM 2>/dev/null; sleep 15; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo KEEPOUT_SCRIPT_DONE
