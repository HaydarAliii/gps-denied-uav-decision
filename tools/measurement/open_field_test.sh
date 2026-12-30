#!/bin/bash
# GNSS loss in an open field (23.12): the LiDAR odometry does not start (no structure in the scan). On the 40 m route
# the vehicle loses GNSS at metre 20, the decision node stops it, waits 4 s and lands it. With the camera vehicle the
# bridge gives PX4 the camera (aligned to PX4), without the camera there is only optical flow. Flights with a log are
# skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
export DECISION=1 WORLD=acik_alan
T=~/GP/tools/measurement/odometry_test.sh; K=~/GP/decision_tests/logs
for i in 1 2 3; do ran $K/acik_alan_kamerali_akisli_zeminli_gpssiz_$i || CAMERA=1 bash $T $i gnss_denied; done
for i in 1 2 3; do ran $K/acik_alan_akisli_zeminli_gpssiz_$i || FLOW=1 bash $T $i gnss_denied; done
echo OPEN_FIELD_DONE
