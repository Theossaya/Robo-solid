#!/usr/bin/env bash
# Detached launcher for stage8_regression.sh (logs to results/stage8/regression/regression_console.txt)
bash /mnt/c/Users/Blue/Robo-solid/tools/wsl/stage8_regression.sh "$@" >> /mnt/c/Users/Blue/Robo-solid/results/stage8/regression/regression_console.txt 2>&1
