#!/usr/bin/env bash
# Print the installed Nav2 Jazzy reference configs used as templates for Stage 5.
S=/opt/ros/jazzy/share
echo "== nav2_bringup params"; ls $S/nav2_bringup/params/
echo "== nav2_bringup launch"; ls $S/nav2_bringup/launch/
echo "== stamped / smoother / monitor keys"; grep -nE "enable_stamped_cmd_vel|cmd_vel_in_topic|cmd_vel_out_topic|velocity_smoother|collision_monitor|docking_server|observation_sources|polygons|footprint|robot_radius|controller_plugins|FollowPath|plugin:" $S/nav2_bringup/params/nav2_params.yaml | head -60
echo "== collision monitor example"; ls $S/nav2_collision_monitor/params/ 2>/dev/null
echo "== docking example"; ls $S/opennav_docking/ 2>/dev/null; find $S/opennav_docking -name "*.yaml" | head
echo "== slam_toolbox configs"; ls $S/slam_toolbox/config/
echo "== route"; ls $S/nav2_route/ 2>/dev/null | head
