#!/usr/bin/env bash
# Diagnose the IP-04 -> IP-05 planning failure: output results/stage7/ip05_barrier_probe.txt
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
OUT=$ROVER_REPO/results/stage7
bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
ros2 launch rover_navigation nav.launch.py mode:=amcl > $OUT/sim_ip05_barrier_probe.log 2>&1 &
SIM=$!
sleep 60
python3 $ROVER_REPO/tools/wsl/phantom_trace.py > $OUT/phantom_trace_console.txt 2>&1 &
TRACE=$!
# render-seam check on the raw and the filtered scan (D-106)
timeout 900 python3 $ROVER_REPO/tools/wsl/scan_seam_check.py 300 /scan_raw > $OUT/scan_seam_check_console.txt 2>&1
timeout 900 python3 $ROVER_REPO/tools/wsl/scan_seam_check.py 300 /scan >> $OUT/scan_seam_check_console.txt 2>&1
timeout 14400 python3 $ROVER_REPO/tools/wsl/ip05_barrier_probe.py "$@" > $OUT/ip05_barrier_probe${1:+_$1}.txt 2>&1
kill -INT $TRACE 2>/dev/null; sleep 5
kill -INT $SIM 2>/dev/null; sleep 15; bash $ROVER_REPO/tools/wsl/clean_sim.sh >/dev/null
echo IP05_PROBE_SCRIPT_DONE
