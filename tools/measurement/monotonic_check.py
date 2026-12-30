"""Stage 5b (29.12.2026): is the MLP (8 inputs) monotonic in the remaining path? Only on the training seeds, the test
set is not touched.

Usage (in WSL): THRESHOLD_METHOD=np ~/gp_ml/bin/python monotonic_check.py <dataset folder> <output folder>

The model is trained on all training seeds. The threshold is chosen from the leave-one-seed-out predictions with the
Neyman-Pearson umbrella algorithm (the threshold used on the vehicle). Then, for each training flight, the other
inputs are held fixed and only the remaining path is swept from 0 to 1200 m. Two things are counted:
  increase: steps where the score rises as the remaining path grows (monotonicity violation)
  flip: flights whose decision turns from "land" to "continue" as the remaining path grows (the violation that
        matters for safety)
This is not a proof, it only looks around the data points (Liu et al. 2020 for a certified method).
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).parent))
import cross_validation as cv  # noqa: E402

GRID = np.arange(0, 1201, 10.0)


def main():
    ds, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    df = pd.read_csv(ds / 'features.csv')
    tr = df[df.split == 'train'].reset_index(drop=True)
    features = [c for c in df.columns if c not in cv.ID_COLUMNS and tr[c].nunique() > 1]
    v = dict(features=features, X=tr[features].fillna(0).values, y=tr.label.values,
             remaining=tr.remaining_path_m.values)
    seed, everything = tr.seed.values, np.arange(len(tr))

    inner = np.zeros(len(tr))
    for s in sorted(set(seed)):
        inner[seed == s] = cv.mlp_few(v, everything[seed != s], everything[seed == s])
    threshold = cv.np_threshold(v['y'], inner)

    sel = [features.index(g) for g in cv.FEW_INPUTS]
    k = cv.FEW_INPUTS.index('remaining_path_m')
    # Same training as mlp_few, the sweep needs the model object
    X, y = v['X'][:, sel], v['y']
    rare = np.where(y == 1)[0]
    extra = np.random.default_rng(0).choice(rare, size=(y == 0).sum() - len(rare), replace=True)
    i = np.concatenate([np.arange(len(y)), extra])
    model = cv.make_pipeline(cv.StandardScaler(), cv.MLPClassifier(hidden_layer_sizes=(16, 8), alpha=1e-2,
                                                                   max_iter=3000, random_state=0)).fit(X[i], y[i])
    assert np.allclose(model.predict_proba(X)[:, 1], cv.mlp_few(v, everything, everything))

    rows = []
    for j in range(len(tr)):
        Z = np.repeat(X[j:j + 1], len(GRID), axis=0)
        Z[:, k] = GRID
        p = model.predict_proba(Z)[:, 1]
        diff = np.diff(p)
        go_on = p >= threshold
        flip = ~go_on[:-1] & go_on[1:]
        rows.append(dict(flight=tr.flight[j], density=tr.density[j], label=int(y[j]),
                         increase_steps=int((diff > 1e-6).sum()), max_increase=float(diff.max(initial=0)),
                         flip=bool(flip.any()), flip_m=float(GRID[1:][flip].max()) if flip.any() else None,
                         continue_limit_m=float(GRID[go_on].max()) if go_on.any() else None))
    r = pd.DataFrame(rows)
    summary = dict(threshold=float(threshold), flights=len(r), flights_with_increase=int((r.increase_steps > 0).sum()),
                   max_increase=float(r.max_increase.max()), flights_with_flip=int(r.flip.sum()),
                   farthest_continue_m=float(r.continue_limit_m.max()) if r.continue_limit_m.notna().any() else None)
    print(json.dumps(summary, indent=1))
    print(r[r.flip | (r.max_increase > 0.05)].sort_values('max_increase', ascending=False).head(15).to_string(index=False))
    print('\nFarthest remaining path with a continue decision (per flight, flights that can continue):')
    print(r.continue_limit_m.describe().round(0).to_string())
    r.to_csv(out / 'monotonic_check.csv', index=False)
    (out / 'monotonic_check.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')


if __name__ == '__main__':
    main()
