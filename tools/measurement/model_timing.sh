#!/bin/bash
# Model run time measurement (29.12.2026). Built outside the package, result data_collection/model_np/model_timing.json
set -e
R=~/gp_packages/onnxruntime; K=~/GP/gps-denied-uav-decision/ros2/decision_node
g++ -O2 -std=c++17 -I$K/include -I$R/include $K/tools/model_timing.cpp -L$R/lib -lonnxruntime -Wl,-rpath,$R/lib -o ~/gp_packages/model_timing
~/gp_packages/model_timing ~/GP/data_collection/model_np/mlp.onnx 10000 | tee ~/GP/data_collection/model_np/model_timing.json
lscpu | grep "Model name"
