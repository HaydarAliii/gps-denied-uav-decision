#!/bin/bash
# C++ input computation and the ONNX model against Python on the 218 recorded flights (29.12.2026).
# Result data_collection/model_np/cpp_check.json
set -e
source ~/GP/tools/measurement/env.sh
cd ~/GP/tools/measurement
D=~/gp_packages/input_check; mkdir -p $D
python3 input_check.py export $D/rows.csv ~/GP/data_collection/logs/*
M=~/GP/data_collection/model_np
~/gp_ws/install/decision_node/lib/decision_node/input_check $M/mlp.onnx < $D/rows.csv > $D/cpp.csv
wc -l $D/cpp.csv
~/gp_ml/bin/python input_check.py compare $D/cpp.csv ~/GP/data_collection/dataset/features.csv $M/mlp.pkl $M/cpp_check.json
echo CHECK_DONE
