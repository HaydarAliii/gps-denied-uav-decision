#!/bin/bash
# Measurement flight in the open field with GNSS on: the LiDAR and camera odometry are compared with the ground truth
WORLD=acik_alan CAMERA=1 bash ~/GP/tools/measurement/odometry_test.sh 1
echo MEASURE_DONE
