#!/usr/bin/env bash
# Point-turn drift test on the flat test course. Usage: run_spin.sh <label>
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
label=${1:-spin}
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_bringup sim.launch.py cameras:=false > $ROVER_REPO/results/stage5/sim_spin_$label.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout 15 ros2 control list_controllers 2>/dev/null | grep diff_drive_controller | grep -q " active" && break
done
ros2 control list_controllers 2>/dev/null | grep diff_drive_controller
timeout 1500 ros2 run rover_bringup spin_test.py --label $label 2>&1 | grep -E "^spin|SPIN|Traceback|Error"
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo SPIN_SCRIPT_DONE
