#!/usr/bin/env bash
S=/opt/ros/jazzy
echo "== libs mentioning enable_stamped_cmd_vel:"
grep -l "enable_stamped_cmd_vel" $S/lib/*.so 2>/dev/null | head
echo "== nav2 version"; grep -m1 "<version>" $S/share/nav2_bringup/package.xml
echo "== default sections (top-level keys)"; grep -nE "^[a-z_]+:" $S/share/nav2_bringup/params/nav2_params.yaml
echo "== docking_server block"; sed -n '/^docking_server:/,/^[a-z_]*:$/p' $S/share/nav2_bringup/params/nav2_params.yaml | head -70
echo "== collision_monitor block"; sed -n '/^collision_monitor:/,/^docking_server:/p' $S/share/nav2_bringup/params/nav2_params.yaml
echo "== velocity_smoother block"; sed -n '/^velocity_smoother:/,/^collision_monitor:/p' $S/share/nav2_bringup/params/nav2_params.yaml
echo "== bringup launch args"; grep -nE "DeclareLaunchArgument\(|'use_composition'|'autostart'|'slam'|'map'" $S/share/nav2_bringup/launch/bringup_launch.py | head -30
echo "== navigation_launch nodes"; grep -nE "package='|executable='|plugin=" $S/share/nav2_bringup/launch/navigation_launch.py | head -40
