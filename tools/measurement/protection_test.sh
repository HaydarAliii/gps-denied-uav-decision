#!/bin/bash
# Return check of the bridge: shifted (5 m) and correct (0 m) return, 3 runs each. Flights with a log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
T=~/GP/tools/measurement/odometry_test.sh; K=~/GP/bridge_tests
for i in 1 2 3; do for k in 5 0; do
  ran $K/protected/kayma_${k}_$i || SHIFT=$k bash $T $i gnss_denied hover
done; done
ran $K/unprotected/kayma_5_3 || RETURN_CHECK=0 SHIFT=5 bash $T 3 gnss_denied hover
# With the check on, an ordinary mission must not be disturbed
[ -d $K/protected/duz_ucus ] || { bash $T koruma gnss_denied; mv ~/GP/gnss_denied_flight/logs/gpssiz_koruma $K/protected/duz_ucus; }
echo PROTECTION_DONE
