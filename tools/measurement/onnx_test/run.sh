#!/bin/bash
# Builds onnx_test and compares the Python and C++ probabilities on three flights of the dataset.
set -e
cd ~/GP/tools/measurement/onnx_test
cmake -S . -B ~/gp_packages/onnx_test_build -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build ~/gp_packages/onnx_test_build 2>&1 | tail -2
M=~/GP/data_collection/model_np/mlp.onnx
# Three flights: highest, lowest and closest to the threshold
~/gp_ml/bin/python - <<'P' > /tmp/onnx_sample.txt
import os, pickle, pandas as pd
gp = os.path.expanduser('~/GP')
d = pickle.load(open(f'{gp}/data_collection/model_np/mlp.pkl', 'rb'))
df = pd.read_csv(f'{gp}/data_collection/dataset/features.csv')
p = d['model'].predict_proba(df[d['features']].to_numpy())[:, 1]
for i in [int(p.argmax()), int(p.argmin()), int(abs(p - d['threshold']).argmin())]:
    print(df['flight'].iloc[i], repr(p[i]), *df[d['features']].iloc[i].tolist())
P
while read flight py g1 g2 g3 g4 g5 g6 g7 g8; do
  echo "$flight python=$py c++=$(~/gp_packages/onnx_test_build/onnx_test $M $g1 $g2 $g3 $g4 $g5 $g6 $g7 $g8 | awk '{print $2}')"
done < /tmp/onnx_sample.txt
