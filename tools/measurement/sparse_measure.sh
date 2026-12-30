#!/bin/bash
# Sparse forest (26.12): measurement flights with GNSS on. In three worlds that keep 25%, 10% and 5% of the cam_ormani
# trees the LiDAR and camera odometry are compared with the ground truth. Goal: at which density the LiDAR starts to
# break down.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
for o in 25 10 05; do
  ran ~/GP/lidar_odometry/logs/seyrek_${o}_kamerali_akisli_rota_1 || WORLD=seyrek_$o CAMERA=1 bash ~/GP/tools/measurement/odometry_test.sh 1
done
echo SPARSE_MEASURE_DONE
