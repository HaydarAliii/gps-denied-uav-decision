#!/bin/bash
# Optical flow vehicle with EKF2_DELAY_MAX 200 ms (22.12)
export DECISION=1 GROUND_CHECK=true FLOW=1 DELAY_MAX=200
T=~/GP/tools/measurement/odometry_test.sh
MOVING_AT=12 SHIFT=5 bash $T 1 gnss_denied hover
LOSS_TIME=30 MOVING_AT=12 SHIFT=0 bash $T 1 gnss_denied hover
echo TRIAL_DONE
