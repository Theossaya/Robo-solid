#!/usr/bin/env bash
# Isolated sim battery test (Stage 7, rule 4): no simulator; the test drives /clock, odometry and dock contacts.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
CFG=$(ros2 pkg prefix rover_gazebo)/share/rover_gazebo/config/sim_battery.yaml
ros2 run rover_gazebo sim_battery.py --ros-args --params-file $CFG > /tmp/sim_battery.log 2>&1 &
B=$!
sleep 3
timeout 300 ros2 run rover_gazebo sim_battery_test.py 2>&1 | grep -E "^battery|BATTERY|Traceback|Error"
kill $B 2>/dev/null
grep -E "usable|contacts" /tmp/sim_battery.log | head -3
