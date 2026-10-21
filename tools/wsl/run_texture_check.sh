#!/usr/bin/env bash
# Texture check (D-090): for each inspection station, spawn the robot at the station pose with cameras on, aim the head
# with the station's camera_aim, run one camera-mode inspection and keep the record + overlay.
# Demonstration only: the textures are held-out real photos rendered in Gazebo; accuracy comes from eval_test.json.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
export PYTHONPATH=$PYTHONPATH:$HOME/perception_venv/lib/python3.12/site-packages
OUT=$ROVER_REPO/results/stage6/texture_check; rm -rf $OUT; mkdir -p $OUT
ST=$(ros2 pkg prefix rover_navigation)/share/rover_navigation/config/stations.yaml
for sid in IP-01 IP-02 IP-03 IP-04 IP-05; do
    read X Y YAW PAN TILT ASSET LEVEL < <(python3 -c "
import yaml; s=yaml.safe_load(open('$ST'))['stations']['$sid']
print(s['world']['x'], s['world']['y'], s['world']['yaw'], s['camera_aim_deg']['pan'], s['camera_aim_deg']['tilt'], s['asset'], s['surface_texture']['level'])")
    bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
    ros2 launch rover_bringup sim.launch.py world:=industrial_plant.sdf cameras:=true thermal:=false x:=$X y:=$Y yaw:=$YAW \
        > $OUT/sim_$sid.log 2>&1 &
    for i in $(seq 1 30); do sleep 5; timeout 15 ros2 control list_controllers 2>/dev/null | grep pan_tilt_controller | grep -qw active && break; done
    ros2 run rover_perception aim_server.py > /dev/null 2>&1 &
    ros2 run rover_perception perception_node.py --ros-args -p use_sim_time:=true -p source:=camera \
        -p output_dir:=$OUT/$sid -p max_image_age_s:=3.0 > /dev/null 2>&1 &
    sleep 15
    timeout 120 ros2 service call /pan_tilt/aim rover_interfaces/srv/Aim "{pan_deg: $PAN, tilt_deg: $TILT, timeout_s: 15.0}" | grep -o "success=[A-Za-z]*" | head -1
    sleep 3
    R=$(timeout 120 ros2 service call /perception/inspect rover_interfaces/srv/Inspect "{point_id: '$sid', asset_id: '$ASSET'}" | grep -o "message='[^']*'")
    echo "texcheck $sid texture=$LEVEL -> $R"
    pkill -f perception_node.py; pkill -f aim_server.py
done
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo TEXTURE_CHECK_DONE
