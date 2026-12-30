#!/bin/bash
# The same 6 flights as moving_test.sh, this time with the decision node running. Plus a mission where the LiDAR is
# never corrupted: does the decision node stop the vehicle for nothing. Flights with a log are skipped.
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
export DECISION=1
# The 21-22.12 flights had no ground check. To reproduce them: GROUND_CHECK=false bash decision_test.sh
export GROUND_CHECK=${GROUND_CHECK:-true}
T=~/GP/tools/measurement/odometry_test.sh; K=~/GP/decision_tests/logs
if [ "$CAMERA" = 1 ]; then
  # Vehicle with camera: while LiDAR is lost or rejected the bridge gives PX4 the camera position. Same 12 m losses.
  for i in 1 2 3; do ran $K/kamerali_akisli_zeminli_hareketli_kayma_5_$i || MOVING_AT=12 SHIFT=5 bash $T $i gnss_denied hover; done
  for i in 1 2 3; do ran $K/kamerali_akisli_zeminli_hareketli_kayip30_kayma_0_$i || LOSS_TIME=30 MOVING_AT=12 SHIFT=0 bash $T $i gnss_denied hover; done
  echo CAMERA_DONE; exit 0
fi
if [ "$FLOW" = 1 ]; then
  # Vehicle with optical flow: plain GNSS-free mission, shifted return at metre 12 (where it hit a tree) and LiDAR that
  # never returns (4 s limit)
  ran $K/akisli_zeminli_gpssiz_duz || bash $T duz gnss_denied
  for i in 1 2 3; do ran $K/akisli_zeminli_hareketli_kayma_5_$i || MOVING_AT=12 SHIFT=5 bash $T $i gnss_denied hover; done
  for i in 1 2 3; do ran $K/akisli_zeminli_hareketli_kayip30_kayma_0_$i || LOSS_TIME=30 MOVING_AT=12 SHIFT=0 bash $T $i gnss_denied hover; done
  echo FLOW_DONE; exit 0
fi
if [ "$GROUND_CHECK" = true ]; then
  # Ground check: the loss at metre 12 (where it hit a tree) and one correct return
  for i in 1 2 3; do ran $K/zeminli_hareketli_kayma_5_$i || MOVING_AT=12 SHIFT=5 bash $T $i gnss_denied hover; done
  ran $K/zeminli_hareketli_kayma_0_1 || MOVING_AT=12 SHIFT=0 bash $T 1 gnss_denied hover
  # 4 s limit: the LiDAR never returns during the flight (30 s loss), the decision node lands at second 4
  for i in 1 2 3; do ran $K/zeminli_hareketli_kayip30_kayma_0_$i || LOSS_TIME=30 MOVING_AT=12 SHIFT=0 bash $T $i gnss_denied hover; done
  # Velocity fallback: the velocity of the rejected odometry goes to PX4, the horizontal drift during landing is measured
  for i in 1 2 3; do ran $K/zeminli_hizli_hareketli_kayma_5_$i || VELOCITY_FALLBACK=1 MOVING_AT=12 SHIFT=5 bash $T $i gnss_denied hover; done
  # Velocity fallback with a wrong velocity: 0.3 m/s passes the 1 m/s comparison of the bridge, 2.0 m/s must not
  for h in 0.3 2.0; do for i in 1 2 3; do
    ran $K/zeminli_hizli_hareketli_hatali${h}_kayma_5_$i || VELOCITY_ERROR=$h VELOCITY_FALLBACK=1 MOVING_AT=12 SHIFT=5 bash $T $i gnss_denied hover
  done; done
  echo GROUND_DONE; exit 0
fi
for i in 1 2 3; do for k in 5 0; do
  ran $K/hareketli_kayma_${k}_$i || MOVING_AT=12 SHIFT=$k bash $T $i gnss_denied hover
done; done
ran $K/gpssiz_duz || bash $T duz gnss_denied
# Stop rule at an open spot: loss at metre 24, the vehicle stops near metre 30 (nearest tree ~3 m)
for i in 1 2 3; do
  ran $K/hareketli24_kayma_5_$i || MOVING_AT=24 SHIFT=5 bash $T $i gnss_denied hover
done
echo DECISION_DONE
