#!/usr/bin/env bash
# Camera-mode check (Stage 6): Nav2 + AMCL + cameras on; aim the head, inspect a simulated camera frame.
# Plumbing check only (the world has no corrosion textures yet): pose, aim and image source must appear in the record.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
export PYTHONPATH=$PYTHONPATH:$HOME/perception_venv/lib/python3.12/site-packages
OUT=$ROVER_REPO/results/stage6; mkdir -p $OUT
INS=$HOME/inspections/camera_test; rm -rf $INS
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl cameras:=true > $OUT/sim_camera_test.log 2>&1 &
SIM=$!
for i in $(seq 1 40); do
    sleep 10
    timeout 20 ros2 lifecycle get --no-daemon --spin-time 5 /amcl 2>/dev/null | grep -q "^active" && break
done
ros2 run rover_perception aim_server.py > $OUT/aim_server.log 2>&1 &
ros2 run rover_perception perception_node.py --ros-args -p use_sim_time:=true -p source:=camera -p output_dir:=$INS \
    -p max_image_age_s:=3.0 > $OUT/perception_node.log 2>&1 &
sleep 20
timeout 120 ros2 service call /pan_tilt/aim rover_interfaces/srv/Aim "{pan_deg: -30.0, tilt_deg: -10.0, timeout_s: 10.0}" | tail -2
timeout 120 ros2 service call /perception/inspect rover_interfaces/srv/Inspect "{point_id: 'HOME-CHECK', asset_id: 'DOCK'}" | tail -3 | cut -c1-600
cp $INS/*.json $OUT/camera_mode_record.json 2>/dev/null; cp $INS/*_overlay.jpg $OUT/camera_mode_overlay.jpg 2>/dev/null
pkill -f perception_node.py; pkill -f aim_server.py; kill $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo CAMERA_SCRIPT_DONE
