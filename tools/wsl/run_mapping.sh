#!/usr/bin/env bash
# Stage 5 mapping run: sim + SLAM Toolbox + Nav2, drive the exploration route, save the map.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
OUT=$ROVER_REPO/results/stage5; mkdir -p $OUT
ros2 launch rover_navigation nav.launch.py mode:=slam > $OUT/sim_mapping.log 2>&1 &
SIM=$!
sleep 60
timeout 5400 ros2 run rover_navigation explore_map.py 2>&1 | grep -vE "^\[INFO\].*(Navigating|Feedback|Estimated)" | tail -40
kill $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo MAPPING_SCRIPT_DONE
