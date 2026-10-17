#!/usr/bin/env bash
# Stage 2 test suite: calibrated drive tests + terrain runs. Results in results/stage2/.
D=/mnt/c/Users/Blue/Robo-solid/tools/wsl
bash $D/run_drive_test.sh calibrated full cameras:=false
bash $D/run_drive_test.sh uneven terrain cameras:=false x:=-1.6 y:=-4.0
bash $D/run_drive_test.sh ramp10 terrain cameras:=false x:=0.0 y:=5.0
bash $D/run_drive_test.sh calibrated_cameras full cameras:=true
echo SUITE_DONE
