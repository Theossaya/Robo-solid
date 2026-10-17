#!/usr/bin/env bash
# Kill leftover Gazebo / ROS processes from earlier runs (never matches this script's own command line).
for pat in "gz sim" "ros2 launch" "parameter_bridge" "robot_state_publisher" "ekf_node" "drive_test.py" "ros2_daemon"; do
  pkill -f -- "$pat" 2>/dev/null
done
sleep 2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
echo "remaining: $(pgrep -fc 'gz sim|ros2 launch' || true)"
