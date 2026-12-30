#!/bin/bash
# Runs the baseline flights in a row. Flights with a log are skipped, a failed one is tried once more.
# Usage: baseline_batch.sh <number of runs>
# A flight counts as done if its log exists (flight.ulg, or ucus.ulg for flights recorded before 30.12.2026)
ran() { [ -f "$1/flight.ulg" ] || [ -f "$1/ucus.ulg" ]; }
K=~/GP/baseline/logs
for round in 1 2; do
  for i in $(seq 1 "${1:-5}"); do
    for s in hover:asili route:rota; do
      ran "$K/PX4_${s#*:}_$i" && continue
      l=""; [ "$i" = 1 ] && l=lidar
      bash ~/GP/tools/measurement/baseline.sh ${s%%:*} $i $l
    done
  done
done
echo BASELINE_DONE
