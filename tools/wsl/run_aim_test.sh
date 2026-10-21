#!/usr/bin/env bash
# Isolated pan/tilt aim service test (Stage 6, rule 4): sim (test course, no cameras) + aim_server + aim_test.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage6; mkdir -p $OUT
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_bringup sim.launch.py cameras:=false > $OUT/sim_aim_test.log 2>&1 &
SIM=$!
for i in $(seq 1 30); do
    sleep 5
    timeout 15 ros2 control list_controllers 2>/dev/null | grep pan_tilt_controller | grep -qw active && break
done
ros2 run rover_perception aim_server.py > $OUT/aim_server.log 2>&1 &
AIM=$!
timeout 900 ros2 run rover_perception aim_test.py 2>&1 | grep -E "^aim|AIM TEST|Traceback|Error"
kill $AIM $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
grep -E "limits" $OUT/aim_server.log | head -2
echo AIM_SCRIPT_DONE
