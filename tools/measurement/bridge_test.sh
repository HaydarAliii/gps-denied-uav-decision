#!/bin/bash
# Return of the bridge after a loss with a wrong position (SHIFT 0 and 5 m) and all GNSS-free flights. Flights with a
# log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
T=~/GP/tools/measurement/odometry_test.sh
for i in 1 2 3; do for k in 5 0; do
  ran ~/GP/bridge_tests/protected/kayma_${k}_$i || SHIFT=$k bash $T $i gnss_denied hover
done; done
echo SHIFT_DONE
for i in 2 3 4 5; do ran ~/GP/gnss_denied_flight/logs/gpssiz_$i || bash $T $i gnss_denied; done
bash ~/GP/tools/measurement/cut_moments.sh 3
echo ALL_DONE
