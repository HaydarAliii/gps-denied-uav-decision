#!/bin/bash
# First closed-loop Edge AI trial (29.12.2026): one training flight where the model says continue, one where it says land.
cd ~/GP/tools/measurement
METHOD=edge_ai bash data_flight.sh v_tam_t102 0.95 1
METHOD=edge_ai bash data_flight.sh v_05_t105 0.15 1
for k in ~/GP/evaluation/logs/edge_ai/*; do echo "== $k"; grep -h "edge_ai\|STATE\|landing\|RESULT" "$k/decision.log" "$k/run.log" | head -20; done
echo TRIAL_DONE
