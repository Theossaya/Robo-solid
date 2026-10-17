#!/usr/bin/env bash
# Usage: run_drive_test.sh <label> <mode: full|terrain> [extra launch args...]
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
label=${1:-run}; mode=${2:-full}; shift 2
bash /mnt/c/Users/Blue/Robo-solid/tools/wsl/clean_sim.sh >/dev/null   # leftovers slow the sim (RTF 0.46 -> 0.17) and block startup
OUT_DIR=$ROVER_REPO/results/${RESULTS_STAGE:-stage2}
LOG=$OUT_DIR/sim_$label.log
mkdir -p "$(dirname "$LOG")"
ros2 launch rover_bringup sim.launch.py thermal:=false "$@" > "$LOG" 2>&1 &
SIM=$!
for i in $(seq 1 90); do
  sleep 2
  ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break
done
timeout 1500 ros2 run rover_bringup drive_test.py --ros-args -p label:=$label -p mode:=$mode -p use_sim_time:=true -p out_dir:=$OUT_DIR 2>&1 \
  | grep -E "drive_test|Error|error|Traceback" | tail -5
kill $SIM 2>/dev/null; sleep 1; pkill -f "gz sim" 2>/dev/null
