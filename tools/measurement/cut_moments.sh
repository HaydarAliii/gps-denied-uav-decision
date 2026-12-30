#!/bin/bash
# Tries the GNSS cut at different moments of the mission. Flights with a log are skipped. Usage: cut_moments.sh <runs>
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }  # flight.ulg, or ucus.ulg before 30.12.2026
K=~/GP/gnss_denied_flight/logs
for round in 1 2; do for i in $(seq 1 "${1:-3}"); do for a in hover:asili 7:7 33:33; do
  ran "$K/gpssiz_${a#*:}_$i" || bash ~/GP/tools/measurement/odometry_test.sh $i gnss_denied ${a%%:*}
done; done; done
echo CUT_DONE
