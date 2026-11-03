#!/usr/bin/env bash
# D-105/D-106 final verification (final configuration: NavFn + RPP, D-098 BT, directional stop zone, equipment-cluster
# keepouts, sim LiDAR seam filter): keepout test, blocked-goal test A-D, barrier fault mission, two missions with docking
# Usage: run_final_regression.sh [--from keepout|blocked|faults|missions]   (resume an interrupted chain)
R=/mnt/c/Users/Blue/Robo-solid/tools/wsl
FROM=keepout
[ "$1" = "--from" ] && FROM=$2
steps="keepout blocked faults missions"
case " $steps " in *" $FROM "*) ;; *) echo "unknown step $FROM"; exit 2 ;; esac
run=0
for s in $steps; do
  [ "$s" = "$FROM" ] && run=1
  [ $run = 1 ] || continue
  case $s in
    keepout)  bash $R/run_keepout_test.sh ;;
    blocked)  bash $R/run_blocked_goal_test.sh ;;
    faults)   bash $R/run_full_mission.sh faults blocker:=6.0,5.30,0.6,1.9 inject_fail:=IP-03:1,IP-04:2 inject_delay_s:=IP-05:200 cameras:=false perception_source:=replay ;;
    missions) bash $R/run_mission.sh final_reval --runs 2 --dock-each ;;
  esac
done
echo REGRESSION_DONE
