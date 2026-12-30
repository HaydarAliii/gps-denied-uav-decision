#!/bin/bash
# Stage 6 analysis chain (29.12.2026): labels, ordinal outcome, clmm (R), sensitivity and secondary tests.
source ~/GP/tools/measurement/env.sh
cd ~/GP/tools/measurement; D=~/GP/evaluation
for m in conservative rule edge_ai forced; do
  F=$(ls -d $D/logs/$m/v_*/ 2>/dev/null)
  [ -n "$F" ] && python3 label.py $F > $D/labels_$m.jsonl
done
python3 evaluation_summary.py $D/results.csv
~/gp_packages/r_env/bin/Rscript evaluation_clmm.R $D/results.csv $D/clmm.csv
~/gp_ml/bin/python evaluation_analysis.py $D/results.csv $D/clmm.csv $D/analysis.json
