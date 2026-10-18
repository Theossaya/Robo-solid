#!/usr/bin/env bash
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
pkill -f "gz sim" 2>/dev/null; pkill -f "ros2 launch" 2>/dev/null; sleep 2
ros2 launch rover_bringup sim.launch.py thermal:=false "$@" > /tmp/ekf_diag.log 2>&1 &
SIM=$!
for i in $(seq 1 60); do sleep 2; ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break; done
sleep 3
python3 /mnt/c/Users/Blue/Robo-solid/tools/wsl/ekf_diag.py
kill $SIM; sleep 1; pkill -f "gz sim"
