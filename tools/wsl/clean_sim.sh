#!/usr/bin/env bash
# Kill leftover Gazebo / ROS / Nav2 processes from earlier runs (never matches this script's own command line).
PATS=("gz sim" "ros2 launch" "parameter_bridge" "robot_state_publisher" "ekf_node" "drive_test.py" "explore_map.py"
      "mission_test.py" "controller_server" "planner_server" "bt_navigator" "behavior_server" "smoother_server"
      "waypoint_follower" "velocity_smoother" "collision_monitor" "opennav_docking" "route_server" "lifecycle_manager"
      "map_server" "map_saver" "amcl" "slam_toolbox" "ros2_daemon" "component_container")
for sig in TERM KILL; do
  for pat in "${PATS[@]}"; do pkill -$sig -f -- "$pat" 2>/dev/null; done
  sleep 2
done
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
left=$(pgrep -f "gz sim|ros2 launch|controller_server|bt_navigator|slam_toolbox" | grep -v $$ | wc -l)
echo "remaining: $left"
