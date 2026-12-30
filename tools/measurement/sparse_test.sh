#!/bin/bash
# Sparse forest (26.12): GNSS cut at metre 20, decision node and camera on. The camera check of the bridge is on: GNSS-
# free LiDAR that diverges more than 1 m from the aligned camera is rejected, the vehicle lands on the camera. Full
# forest for the false alarm check. Flights with a log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
export DECISION=1 CAMERA=1
K=~/GP/decision_tests/logs
for i in 1 2 3; do ran $K/kamerali_akisli_zeminli_gpssiz_$i || bash ~/GP/tools/measurement/odometry_test.sh $i gnss_denied; done
for o in 10 05; do for i in 1 2 3; do
  ran $K/seyrek_${o}_kamerali_akisli_zeminli_gpssiz_$i || WORLD=seyrek_$o bash ~/GP/tools/measurement/odometry_test.sh $i gnss_denied
done; done
echo SPARSE_DONE
