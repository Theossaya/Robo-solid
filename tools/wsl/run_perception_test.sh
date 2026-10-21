#!/usr/bin/env bash
# Isolated perception node test (Stage 6, rule 4): image-replay of held-out real test photos, no simulator.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
export PYTHONUNBUFFERED=1
# OpenVINO lives in the perception venv; append its site-packages after the system ones (system numpy/cv2 win)
export PYTHONPATH=$PYTHONPATH:$HOME/perception_venv/lib/python3.12/site-packages
export INSPECT_OUT=$HOME/inspections/perception_test
rm -rf $INSPECT_OUT
OUT=$ROVER_REPO/results/stage6; mkdir -p $OUT
ros2 run rover_perception perception_node.py --ros-args -p source:=replay \
    -p replay_dir:=$HOME/perception_data/prepared/test/images -p output_dir:=$INSPECT_OUT > $OUT/perception_node.log 2>&1 &
NODE=$!
timeout 300 ros2 run rover_perception perception_test.py 2>&1 | grep -E "^inspect|PERCEPTION TEST|Traceback|Error"
kill $NODE 2>/dev/null
grep -E "model|Error|Traceback" $OUT/perception_node.log | head -3
ls $INSPECT_OUT | head -3; echo "files: $(ls $INSPECT_OUT | wc -l)"
echo PERCEPTION_SCRIPT_DONE
