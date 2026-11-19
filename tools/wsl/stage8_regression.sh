#!/usr/bin/env bash
# Stage 8 rev1 integration regression (task 8.5): the CAD robot with the F4 doubler (+0.73 kg) on the Stage 2/4 drive
# tests and one full Stage 7 mission. Results in results/stage8/regression/ (the Stage 2/4/7 records are untouched).
# Usage: stage8_regression.sh [--from build|drive|cross|mission]
R=/mnt/c/Users/Blue/Robo-solid/tools/wsl
OUT=/mnt/c/Users/Blue/Robo-solid/results/stage8/regression
mkdir -p $OUT
FROM=build; [ "$1" = "--from" ] && FROM=$2
run=0
for s in build drive cross mission; do
  [ "$s" = "$FROM" ] && run=1
  [ $run = 1 ] || continue
  echo "=== $(date -Is) $s"
  case $s in
    build)   bash $R/build.sh ;;
    drive)   RESULTS_STAGE=stage8/regression bash $R/stage2_suite.sh ;;
    cross)   RESULTS_STAGE=stage8/regression bash $R/cross_axle_suite.sh ;;
    mission) MISSION_OUT_ROOT=$OUT/missions bash $R/run_full_mission.sh stage8_nominal ;;
  esac
done
echo "=== $(date -Is) REGRESSION_DONE"
