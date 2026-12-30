"""Threshold of the conservative rule-based layer (stage 6, 29.12.2026).

2209-A: the conservative layer checks odometry health with a fixed threshold that is tuned on the training data of
the model. Of the health signals, the most separating one on the training seeds (101-110) is the RTAB-Map
structural complexity (mean over the decision window). The threshold is chosen with the same method as for the
model: Neyman-Pearson umbrella algorithm, false continue exceeds 5% with a probability of at most 5%.
Rule: structural_complexity_mean > threshold means continue, otherwise land.
Usage: ~/gp_ml/bin/python conservative_threshold.py <features.csv> <output.json>
"""
import json
import sys

import numpy as np
import pandas as pd
from sklearn.metrics import roc_auc_score

from cross_validation import np_threshold

INPUT = 'structural_complexity_mean'
d = pd.read_csv(sys.argv[1])
e = d[d.seed <= 110]
y, x = e.label.to_numpy().astype(int), e[INPUT].to_numpy()
threshold = float(np_threshold(y, x))
go_on = x >= threshold
result = {'input': INPUT, 'threshold': threshold, 'training_flights': int(len(e)), 'training_continue': int(y.sum()),
          'auc': float(roc_auc_score(y, x)), 'continue_recall': int((go_on & (y == 1)).sum()),
          'false_continue': int((go_on & (y == 0)).sum()), 'false_continue_denominator': int((y == 0).sum())}
json.dump(result, open(sys.argv[2], 'w'), indent=2)
print(json.dumps(result, indent=2))
