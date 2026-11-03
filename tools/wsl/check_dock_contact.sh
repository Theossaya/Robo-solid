#!/usr/bin/env bash
# Dock pad contact check (F5): spawn the robot inside the pads' spring-travel zones (5 mm short of the solid pads);
# expect contacts on both pads, sim_battery charging, and no force pushing the robot away. Usage: check_dock_contact.sh [x]
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
X=${1:-1.203}
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
LOG=$ROVER_REPO/results/stage5/sim_contact_check.log
ros2 launch rover_bringup sim.launch.py world:=industrial_plant.sdf cameras:=false x:=$X y:=2.0 yaw:=0.0 > $LOG 2>&1 &
sleep 45
ros2 run rover_gazebo sim_battery.py > /tmp/charger.log 2>&1 &
sleep 5
for side in l r; do
  n=$(timeout 8 gz topic -e -t /dock/contact_$side | grep -c "inspection_rover")
  echo "pad $side: $n rover contact entries in 8 s"
done
echo "battery_state current: $(timeout 15 ros2 topic echo --no-daemon --once /battery_state sensor_msgs/msg/BatteryState 2>/dev/null | grep -E '^current' )"
cat /tmp/charger.log | grep -E "closed|open" | head -3
timeout 15 ros2 topic echo --no-daemon --once /ground_truth/odom nav_msgs/msg/Odometry 2>/dev/null | grep -A3 "position:" | head -4
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
