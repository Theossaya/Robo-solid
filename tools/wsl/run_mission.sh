#!/usr/bin/env bash
# Stage 5 mission tests on the saved map (AMCL). Usage: run_mission.sh <label> [mission_test.py args...]
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
label=${1:-gate}; shift
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
OUT=$ROVER_REPO/results/stage5; mkdir -p $OUT
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_mission_$label.log 2>&1 &
SIM=$!
sleep 60
timeout 14000 ros2 run rover_navigation mission_test.py --label $label "$@" 2>&1 | grep -E "^run |^blocked|^dock|MISSION|Traceback|Error"
kill $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo MISSION_SCRIPT_DONE
