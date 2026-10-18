#!/usr/bin/env bash
# Quick sim sanity check at the home pose: mesh loading, LiDAR self-returns (probe_stop.py). Usage: check_sim.sh
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
LOG=$ROVER_REPO/results/stage5/sim_check.log
ros2 launch rover_bringup sim.launch.py world:=industrial_plant.sdf cameras:=false x:=1.2 y:=2.0 yaw:=0.0 > $LOG 2>&1 &
sleep 50
echo "mesh load failures: $(grep -c 'Failed to load mesh' $LOG)"
python3 $ROVER_REPO/tools/wsl/probe_stop.py
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
