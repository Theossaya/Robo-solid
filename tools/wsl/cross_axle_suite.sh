#!/usr/bin/env bash
# X-001 cross-axle rocking test: drive 2.5 m over diagonal 20 mm and 30 mm plate pairs (FL + RR raised together).
D=/mnt/c/Users/Blue/Robo-solid/tools/wsl
bash $D/run_drive_test.sh cross_axle_20mm terrain cameras:=false x:=-1.2 y:=9.0
bash $D/run_drive_test.sh cross_axle_30mm terrain cameras:=false x:=-1.2 y:=12.0
echo CROSS_AXLE_DONE
