#!/usr/bin/env bash
# Stage 5 mission tests on the saved map (AMCL). Usage: run_mission.sh <label> [mission_test.py args...]
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1    # mission progress lines appear as they happen
label=${1:-gate}; shift
OUT=$ROVER_REPO/results/stage5; mkdir -p $OUT

# Nav2 bring-up occasionally hangs when a lifecycle change_state response is lost under load
# ("failed to send response to /map_server/change_state", smoke mission 4). Relaunch if it isn't active in time.
nav_active() {
    for n in /amcl /bt_navigator /controller_server /docking_server; do
        timeout 20 ros2 lifecycle get --no-daemon --spin-time 5 $n 2>/dev/null | grep -q "^active" || return 1
    done
    timeout 15 ros2 control list_controllers 2>/dev/null | grep "diff_drive_controller" | grep -qw "active" || return 1
}
for attempt in 1 2 3; do
    bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
    ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_mission_$label.log 2>&1 &
    SIM=$!
    ok=0
    for i in $(seq 1 30); do
        sleep 10
        if nav_active; then ok=1; break; fi
    done
    [ $ok = 1 ] && break
    echo "bring-up attempt $attempt: Nav2 not active after 300 s, relaunching"
    cp $OUT/sim_mission_$label.log $OUT/sim_mission_${label}_failed_bringup_$attempt.log
    kill $SIM 2>/dev/null; sleep 2
done
if [ $ok != 1 ]; then echo "MISSION ABORTED: Nav2 bring-up failed 3 times"; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null; exit 1; fi
echo "Nav2 active (bring-up attempt $attempt)"

timeout 14000 ros2 run rover_navigation mission_test.py --label $label "$@" 2>&1 | tee $OUT/mission_$label.out | grep --line-buffered -E "^run |^blocked|^dock|MISSION|Traceback|Error"
kill $SIM 2>/dev/null; sleep 2; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo MISSION_SCRIPT_DONE
