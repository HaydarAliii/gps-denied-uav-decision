"""Stage 5b final measurement: the chosen model is measured once on the test seeds.
28.12: MLP (45 inputs), test 105-106, empirical threshold. Result `data_collection/model_empirical/test_results.json`.
29.12: MLP (8 inputs, user decision, passed the monotonicity check), test 111-112, Neyman-Pearson threshold.

Usage (in WSL): ~/gp_ml/bin/python test_measurement.py <dataset folder> <model folder>

The model is trained on all training seeds. The threshold is chosen from the leave-one-seed-out predictions on the
training seeds with the same rule as cross_validation.py (THRESHOLD_METHOD, false continue at most 5%). The test
flights were used neither for the model nor for the threshold. For comparison the always-land baseline and the
remaining path rule are measured the same way.
The trained model and threshold are written to <model folder>/mlp.pkl (for the ONNX export).
"""
import json
import pickle
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from sklearn.metrics import roc_auc_score

sys.path.insert(0, str(Path(__file__).parent))
import cross_validation as cv  # noqa: E402
from cross_validation import empirical_threshold, mlp_few, np_threshold, remaining_path_rule  # noqa: E402
THRESHOLD = np_threshold if cv.THRESHOLD_METHOD == 'np' else empirical_threshold


def main():
    ds, md = Path(sys.argv[1]), Path(sys.argv[2])
    df = pd.read_csv(ds / 'features.csv')
    tr, ts = df[df.split == 'train'].reset_index(drop=True), df[df.split == 'test'].reset_index(drop=True)
    features = json.loads((md / 'cv_results.json').read_text(encoding='utf-8'))['features']
    v = dict(features=features, X=np.vstack([tr[features].fillna(0).values, ts[features].fillna(0).values]),
             y=np.concatenate([tr.label.values, ts.label.values]),
             remaining=np.concatenate([tr.remaining_path_m.values, ts.remaining_path_m.values]))
    e, d = np.arange(len(tr)), np.arange(len(tr), len(tr) + len(ts))
    seed = tr.seed.values

    results, table = {}, []
    for name, f in [('mlp (few inputs)', mlp_few), ('rule (remaining path)', remaining_path_rule)]:
        inner = np.zeros(len(e))
        for s in sorted(set(seed)):
            inner[seed == s] = f(v, e[seed != s], e[seed == s])
        threshold = THRESHOLD(v['y'][e], inner)
        p = f(v, e, d)
        k = p >= threshold
        y, c = ts.label.values, ts.crashed.values.astype(bool)
        results[name] = dict(threshold=float(threshold), auc=float(roc_auc_score(y, p)),
                             continue_recall=f'{int(k[y == 1].sum())}/{int(y.sum())}',
                             false_continue=f'{int(k[y == 0].sum())}/{int((y == 0).sum())}',
                             false_continue_crashed=f'{int((k & c).sum())}/{int(c.sum())}',
                             flights={u: dict(score=round(float(pp), 3), decision='continue' if kk else 'land',
                                              label='continue' if yy else 'land', to_target_m=h)
                                      for u, pp, kk, yy, h in zip(ts.flight, p, k, y, ts.to_target_m)})
        table.append(dict(model=name, threshold=round(float(threshold), 3), auc=round(results[name]['auc'], 3),
                          continue_recall=results[name]['continue_recall'],
                          false_continue=results[name]['false_continue'],
                          crashed=results[name]['false_continue_crashed']))
        if name == 'mlp (few inputs)':
            mlp_threshold = float(threshold)
    print(pd.DataFrame(table).to_string(index=False))

    m = results['mlp (few inputs)']['flights']
    print('\nMLP: flights it lets continue or labelled continue, and the 5 highest scored land flights')
    for u, r in sorted(m.items(), key=lambda z: -z[1]['score']):
        if r['decision'] == 'continue' or r['label'] == 'continue':
            print(f'  {u:22s} score {r["score"]:.3f} decision {r["decision"]:8s} label {r["label"]:8s} '
                  f'to target {r["to_target_m"]} m')
    for u, r in sorted(((u, r) for u, r in m.items() if r['label'] == 'land'), key=lambda z: -z[1]['score'])[:5]:
        print(f'  land: {u:22s} score {r["score"]:.3f} to target {r["to_target_m"]} m')

    (md / 'test_results.json').write_text(json.dumps(results, indent=1), encoding='utf-8')

    # The model used on the vehicle: same training, same seed (random_state=0 inside mlp())
    sel = [features.index(g) for g in cv.FEW_INPUTS]
    Xe, ye = v['X'][e][:, sel], v['y'][e]
    rare = np.where(ye == 1)[0]
    extra = np.random.default_rng(0).choice(rare, size=(ye == 0).sum() - len(rare), replace=True)
    i = np.concatenate([np.arange(len(ye)), extra])
    model = cv.make_pipeline(cv.StandardScaler(), cv.MLPClassifier(hidden_layer_sizes=(16, 8), alpha=1e-2,
                                                                   max_iter=3000, random_state=0)).fit(Xe[i], ye[i])
    assert np.allclose(model.predict_proba(v['X'][d][:, sel])[:, 1], [m[u]['score'] for u in ts.flight], atol=1e-3)
    with open(md / 'mlp.pkl', 'wb') as f:
        pickle.dump(dict(model=model, threshold=mlp_threshold, features=list(cv.FEW_INPUTS),
                         threshold_method=cv.THRESHOLD_METHOD), f)


if __name__ == '__main__':
    main()
