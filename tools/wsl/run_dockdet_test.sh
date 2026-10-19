#!/usr/bin/env bash
# Isolated dock-detector test (F5): Nav2 + AMCL, detector node on its own, test poses near the dock.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage5
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_dockdet.log 2>&1 &
SIM=$!
for i in $(seq 1 30); do
    sleep 10
    timeout 20 ros2 lifecycle get --no-daemon --spin-time 5 /bt_navigator 2>/dev/null | grep -q "^active" && break
done
# dock_detector now starts with nav.launch.py (log in sim_dockdet.log)

timeout 2400 ros2 run rover_navigation dock_detector_test.py 2>&1 | grep -E "^dockdet|DOCKDET|Traceback|Error"
kill $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
grep "dock_detector]" $OUT/sim_dockdet.log | tail -2
echo DOCKDET_SCRIPT_DONE
