#!/usr/bin/env bash
# Isolated test of scan_seam_filter.py (rule 4): node alone, wall clock, synthetic scans -> results/stage7/scan_seam_filter_test.json
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 run rover_gazebo scan_seam_filter.py --ros-args -p use_sim_time:=false > /tmp/seam_filter_node.log 2>&1 &
NODE=$!
timeout 120 ros2 run rover_gazebo scan_seam_filter_test.py
kill -INT $NODE 2>/dev/null; sleep 2; cat /tmp/seam_filter_node.log
