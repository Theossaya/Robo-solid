#!/usr/bin/env bash
# Full inspection mission (Stage 7). Usage: run_full_mission.sh <label> [launch args, e.g. bag:=true initial_soc:=0.3]
# Results: ~/missions/<label>/ (report, inspections, optional rosbag); report + records copied to results/stage7/missions/<label>/
# (or $MISSION_OUT_ROOT/<label>/)
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
label=${1:-mission}; shift
OUT=${MISSION_OUT_ROOT:-$ROVER_REPO/results/stage7/missions}/$label   # MISSION_OUT_ROOT: e.g. the Stage 8 regression
rm -rf $HOME/missions/$label $OUT; mkdir -p $OUT
echo "$*" > $OUT/launch_args.txt
# Nav2 bring-up sometimes hangs under load ("failed to send response to /controller_server/change_state"; Stage 5,
# Stage 7 fault attempt 8): relaunch if the mission has not started within 900 s wall, up to 3 tries
LOG=$OUT/../sim_mission_$label.log
for attempt in 1 2 3; do
    bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
    rm -rf $HOME/missions/$label
    timeout 28800 ros2 launch rover_mission mission.launch.py label:=$label out_root:=$HOME/missions "$@" > $LOG 2>&1 &
    LP=$!
    started=0
    for i in $(seq 1 90); do
        sleep 10
        grep -aq "mission start\|PREFLIGHT FAILED" $LOG && { started=1; break; }
        kill -0 $LP 2>/dev/null || break
    done
    [ $started = 1 ] && break
    echo "bring-up attempt $attempt: mission not started after 900 s, relaunching"
    cp $LOG $OUT/../sim_mission_${label}_failed_bringup_$attempt.log
    kill -INT $LP 2>/dev/null; sleep 15; kill -9 $LP 2>/dev/null
done
wait $LP
grep -E "\[mission\]|MISSION COMPLETE" $OUT/../sim_mission_$label.log | sed -E 's/^.*\[mission\]/[mission]/' > $OUT/mission_timeline.txt
cp $HOME/missions/$label/mission_report.json $OUT/ 2>/dev/null
cp $HOME/missions/$label/*.json $HOME/missions/$label/*_overlay.jpg $OUT/ 2>/dev/null
[ -d $HOME/missions/$label/rosbag ] && du -sh $HOME/missions/$label/rosbag > $OUT/rosbag_size.txt
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
tail -3 $OUT/mission_timeline.txt
echo FULL_MISSION_DONE
