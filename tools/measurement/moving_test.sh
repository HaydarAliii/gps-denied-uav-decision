#!/bin/bash
# LiDAR loss while the vehicle flies without GNSS at 4 m/s: 3 s loss at metre 12, correct (0 m) or shifted (5 m)
# return, 3 runs each. Flights with a log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
T=~/GP/tools/measurement/odometry_test.sh; K=~/GP/bridge_tests/protected
for i in 1 2 3; do for k in 0 5; do
  ran $K/hareketli_kayma_${k}_$i || MOVING_AT=12 SHIFT=$k bash $T $i gnss_denied hover
done; done
echo MOVING_DONE
