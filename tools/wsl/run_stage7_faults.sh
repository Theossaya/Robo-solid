#!/usr/bin/env bash
# (8 h guard in run_full_mission.sh: the fault mission takes ~3-4 h wall at RTF 0.07-0.15)
# Stage 7 fault missions, run back to back (start hidden from PowerShell; ~3 h wall at RTF ~0.12).
#   faults : perception fails twice at IP-04 and once at IP-03, IP-05 inspection delayed past its budget, IP-02 blocked
#   lowbatt: 30 % SoC with 10x drain -> abort below 25 %, return and dock
R=/mnt/c/Users/Blue/Robo-solid/tools/wsl
bash $R/run_full_mission.sh lowbatt initial_soc:=0.30 drain_scale:=10
bash $R/run_full_mission.sh faults blocker:=6.0,5.30,0.6,1.9 inject_fail:=IP-03:1,IP-04:2 inject_delay_s:=IP-05:200 cameras:=false perception_source:=replay
echo STAGE7_FAULTS_DONE
