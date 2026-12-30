"""Stage 5b model selection (28.12.2026): leave-one-seed-out cross-validation on the training seeds.

Usage (in WSL): ~/gp_ml/bin/python cross_validation.py <dataset folder> <output folder>

In each fold one seed is held out, the models are trained on the other seeds and measured on the held-out one. The
flights of a seed (repeats included) share the same route, so they always stay on the same side. The test seeds are
not read here, the chosen model is measured on them once at the end.

Decision threshold (user decision, 28.12): the false continue rate ("continue" for a flight that had to land) is at
most 5%, and within that limit the threshold with the highest continue recall is chosen. The threshold is chosen
without seeing the held-out seed: in each outer fold a seed-based inner cross-validation is run on the remaining
seeds, and the threshold comes from those inner predictions.

Compared: a baseline that always lands, a one-input rule (remaining path), decision trees, MLPs, monotonic gradient
boosted trees and a small transformer. "Continue" is the rare class, so the losses are class weighted. The metrics
are computed from the pooled outer-fold predictions: AUC, continue recall, false continue, unnecessary landing.
Confidence intervals by resampling flights (bootstrap, class ratio kept). Flights are correlated within a seed, so
the intervals may come out narrower than they are.
"""
import json
import os
import sys
from math import comb
from pathlib import Path

import numpy as np
import pandas as pd
import torch
from sklearn.ensemble import HistGradientBoostingClassifier
from sklearn.metrics import roc_auc_score
from sklearn.neural_network import MLPClassifier
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.tree import DecisionTreeClassifier, export_text

SEEDS = [101, 102, 103, 104]  # main() replaces this with the training seeds of the dataset
ID_COLUMNS = ['flight', 'seed', 'density', 'split', 'label', 'crashed', 'to_target_m']
MAX_FALSE_CONTINUE = 0.05  # user decision (28.12)
# Threshold method (29.12, user decision after the literature review): 'np' is the Neyman-Pearson umbrella algorithm
# (Tong, Feng and Li 2018, Science Advances): the probability that the false continue rate exceeds the limit is at
# most CONFIDENCE_DELTA. 'empirical' is the earlier method: the threshold with the highest continue recall that meets
# the limit on the data at hand.
THRESHOLD_METHOD = os.environ.get('THRESHOLD_METHOD', 'np')
CONFIDENCE_DELTA = 0.05
BOOTSTRAP = 2000
torch.set_num_threads(4)


# ---- Models. Each takes (training indices, prediction indices) and returns a "continue" score ----

def baseline(v, e, d):
    return np.zeros(len(d))


def remaining_path_rule(v, e, d):
    """Untrained one-input rule: the shorter the remaining path, the higher the continue score. Threshold chosen
    outside."""
    return -v['remaining'][d]


def decision_tree(v, e, d, depth=2):
    m = DecisionTreeClassifier(max_depth=depth, min_samples_leaf=3, class_weight='balanced', random_state=0)
    m.fit(v['X'][e], v['y'][e])
    return m.predict_proba(v['X'][d])[:, 1]


def mlp(v, e, d):
    # The sklearn MLP takes no class weights, the rare class is balanced by resampling
    X, y = v['X'][e], v['y'][e]
    rare = np.where(y == 1)[0]
    extra = np.random.default_rng(0).choice(rare, size=max((y == 0).sum() - len(rare), 0), replace=True)
    i = np.concatenate([np.arange(len(y)), extra])
    m = make_pipeline(StandardScaler(), MLPClassifier(hidden_layer_sizes=(16, 8), alpha=1e-2, max_iter=3000,
                                                      random_state=0))
    m.fit(X[i], y[i])
    return m.predict_proba(v['X'][d])[:, 1]


# Few-input set: remaining path and a summary of the odometry quality with GNSS and after the loss. 45 inputs are too
# many for 98 flights. Chosen from domain knowledge (28.12), not by looking at the results.
FEW_INPUTS = ['remaining_path_m', 'structural_complexity_before', 'structural_complexity_mean', 'variance_before',
              'inlier_ratio_before', 'icp_correspondences_before', 'camera_diff_before', 'camera_diff_last']
# The continue score must not grow with the remaining path or time (monotonic constraint, -1)
DECREASING = {'remaining_path_m', 'remaining_time_s'}


def monotonic(v, e, d, inputs=None):
    """Gradient boosted trees, monotonic in the remaining path. In the test measurement the MLP gave a score of 0.995
    to a flight that crashed with 501 m of remaining path (28.12), the constraint rules this out by construction."""
    sel = [v['features'].index(g) for g in (inputs or v['features'])]
    cst = [-1 if v['features'][i] in DECREASING else 0 for i in sel]
    m = HistGradientBoostingClassifier(max_depth=3, max_iter=100, learning_rate=0.1, min_samples_leaf=5,
                                       l2_regularization=1.0, monotonic_cst=cst, class_weight='balanced',
                                       random_state=0)
    m.fit(v['X'][e][:, sel], v['y'][e])
    return m.predict_proba(v['X'][d][:, sel])[:, 1]


def mlp_few(v, e, d):
    sel = [v['features'].index(g) for g in FEW_INPUTS]
    w = dict(v, X=v['X'][:, sel])
    return mlp(w, e, d)


class SmallTransformer(torch.nn.Module):
    """One token per time step. The remaining path is added to the output layer as a global input."""

    def __init__(self, channels, length, d=16):
        super().__init__()
        self.inp = torch.nn.Linear(channels, d)
        self.pos = torch.nn.Parameter(torch.zeros(1, length, d))
        layer = torch.nn.TransformerEncoderLayer(d, nhead=2, dim_feedforward=32, dropout=0.2, batch_first=True)
        self.encoder = torch.nn.TransformerEncoder(layer, num_layers=1)
        self.out = torch.nn.Linear(d + 1, 1)

    def forward(self, x, remaining):
        h = self.encoder(self.inp(x) + self.pos).mean(dim=1)
        return self.out(torch.cat([h, remaining[:, None]], dim=1)).squeeze(1)


def transformer(v, e, d, epochs=300):
    torch.manual_seed(0)
    De, Dd, re_, rd, ye = v['D'][e], v['D'][d], v['remaining'][e], v['remaining'][d], v['y'][e]
    mean, std = De.mean(axis=(0, 1)), De.std(axis=(0, 1)) + 1e-6
    r_mean, r_std = re_.mean(), re_.std() + 1e-6
    t = lambda a: torch.tensor(a, dtype=torch.float32)
    xe, xd, re_t, rd_t = t((De - mean) / std), t((Dd - mean) / std), t((re_ - r_mean) / r_std), t((rd - r_mean) / r_std)
    m = SmallTransformer(De.shape[2], De.shape[1])
    opt = torch.optim.AdamW(m.parameters(), lr=3e-3, weight_decay=1e-2)
    pos = (ye == 1).sum()
    loss = torch.nn.BCEWithLogitsLoss(pos_weight=torch.tensor((len(ye) - pos) / max(pos, 1)))
    for _ in range(epochs):
        m.train()
        opt.zero_grad()
        loss(m(xe, re_t), t(ye)).backward()
        opt.step()
    m.eval()
    with torch.no_grad():
        return torch.sigmoid(m(xd, rd_t)).numpy()


MODELS = {'baseline (always land)': baseline, 'rule (remaining path)': remaining_path_rule,
          'decision tree (depth 2)': decision_tree,
          'decision tree (depth 3)': lambda v, e, d: decision_tree(v, e, d, 3),
          'mlp': mlp, 'mlp (few inputs)': mlp_few,
          'monotonic (all inputs)': monotonic,
          'monotonic (few inputs)': lambda v, e, d: monotonic(v, e, d, FEW_INPUTS),
          'transformer': transformer}
if os.environ.get('MODELS'):  # e.g. MODELS="rule (remaining path),mlp (few inputs)"; the transformer takes 50 minutes
    MODELS = {name: MODELS[name] for name in os.environ['MODELS'].split(',')}


# ---- Threshold selection and metrics ----

def empirical_threshold(y, p):
    """The threshold with the highest continue recall whose false continue rate stays within MAX_FALSE_CONTINUE
    (continue: p >= threshold). On a tie the higher (more cautious) threshold. If none meets it, land always."""
    best, threshold = -1, np.inf
    for e in np.unique(p)[::-1]:
        go = p >= e
        if go[y == 0].mean() > MAX_FALSE_CONTINUE:
            break  # lowering the threshold only increases false continue
        if go[y == 1].sum() > best:
            best, threshold = go[y == 1].sum(), e
    return threshold


def np_threshold(y, p):
    """Neyman-Pearson umbrella algorithm. The class 0 ("land") scores are sorted as t(1)..t(n). If t(k) is chosen,
    the probability that the false continue rate on a new "land" flight exceeds MAX_FALSE_CONTINUE is bounded by
    sum_{j=k}^{n} C(n,j) (1-a)^j a^(n-j). The smallest k for which this is at most CONFIDENCE_DELTA is chosen.
    Continue: score > t(k). The scores here come from inner cross-validation (held-out flights), in place of the
    separate class 0 sample of the paper. Without enough samples (n < log d / log(1-a), 59) land always."""
    p0 = np.sort(p[y == 0])
    n, a = len(p0), MAX_FALSE_CONTINUE
    for k in range(1, n + 1):
        risk = sum(comb(n, j) * (1 - a) ** j * a ** (n - j) for j in range(k, n + 1))
        if risk <= CONFIDENCE_DELTA:
            return np.nextafter(p0[k - 1], np.inf)  # decision score >= threshold, that is score > t(k)
    return np.inf


def outer_predictions(f, v, seed):
    """For each seed: train on the other seeds, choose the threshold from their inner cross-validation, predict the
    held-out seed."""
    score, decision, thresholds = np.zeros(len(seed)), np.zeros(len(seed), bool), {}
    for s in SEEDS:
        d, e = np.where(seed == s)[0], np.where(seed != s)[0]
        inner = np.zeros(len(e))
        for s2 in SEEDS:
            if s2 == s:
                continue
            in_d, in_e = e[seed[e] == s2], e[(seed[e] != s2)]
            inner[seed[e] == s2] = f(v, in_e, in_d)
        threshold = (np_threshold if THRESHOLD_METHOD == 'np' else empirical_threshold)(v['y'][e], inner)
        score[d] = f(v, e, d)
        decision[d] = score[d] >= threshold
        thresholds[str(s)] = None if np.isinf(threshold) else round(float(threshold), 4)
    return score, decision, thresholds


def metrics(y, p, k, crashed):
    return dict(auc=float(roc_auc_score(y, p)) if len(np.unique(p)) > 1 else 0.5,
                continue_recall=k[y == 1].mean(), false_continue=k[y == 0].mean(),
                false_continue_crashed=int((k & crashed).sum()), unnecessary_landing=(~k[y == 1]).mean())


def bootstrap(y, scores, decisions, r):
    """Flights resampled with the class ratio kept. All models are measured on the same samples (paired)."""
    i1, i0 = np.where(y == 1)[0], np.where(y == 0)[0]
    out = {name: {'auc': [], 'continue_recall': [], 'false_continue': []} for name in scores}
    for _ in range(BOOTSTRAP):
        i = np.concatenate([r.choice(i1, len(i1)), r.choice(i0, len(i0))])
        for name in scores:
            p, k = scores[name][i], decisions[name][i]
            out[name]['auc'].append(roc_auc_score(y[i], p) if len(np.unique(p)) > 1 else 0.5)
            out[name]['continue_recall'].append(k[y[i] == 1].mean())
            out[name]['false_continue'].append(k[y[i] == 0].mean())
    return {name: {m: np.array(s) for m, s in d.items()} for name, d in out.items()}


def ci(a):
    return [round(float(np.percentile(a, 2.5)), 3), round(float(np.percentile(a, 97.5)), 3)]


def main():
    ds, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    df = pd.read_csv(ds / 'features.csv')
    npz = np.load(ds / 'sequences.npz', allow_pickle=False)
    order = {u: i for i, u in enumerate(npz['flight'])}
    tr = df[df.split == 'train'].reset_index(drop=True)
    global SEEDS
    SEEDS = sorted(int(t) for t in tr.seed.unique())
    D = npz['X'][[order[u] for u in tr.flight]]

    features = [c for c in df.columns if c not in ID_COLUMNS and tr[c].nunique() > 1]
    channels = [i for i in range(D.shape[2]) if np.ptp(D[:, :, i]) > 0]  # constant channels (lost, reject) dropped
    v = dict(features=features, X=tr[features].fillna(0).values, y=tr.label.values, D=D[:, :, channels],
             remaining=tr.remaining_path_m.values)
    y, seed, crashed = v['y'], tr.seed.values, tr.crashed.values.astype(bool)
    print(f'{len(y)} flights, {y.sum()} continue, {len(features)} features, sequence channels: '
          f'{[str(npz["channels"][i]) for i in channels]}, false continue limit {MAX_FALSE_CONTINUE * 100:.0f}%, '
          f'threshold method {THRESHOLD_METHOD}')

    score, decision, threshold = {}, {}, {}
    for name, f in MODELS.items():
        score[name], decision[name], threshold[name] = outer_predictions(f, v, seed)
        print(f'{name}: done, thresholds per seed {threshold[name]}')

    bs = bootstrap(y, score, decision, np.random.default_rng(0))
    table, results = [], {}
    for name in MODELS:
        m = metrics(y, score[name], decision[name], crashed)
        results[name] = dict(m, thresholds=threshold[name], auc_ci=ci(bs[name]['auc']),
                             continue_recall_ci=ci(bs[name]['continue_recall']),
                             false_continue_ci=ci(bs[name]['false_continue']))
        table.append(dict(model=name, auc=f"{m['auc']:.2f} [{ci(bs[name]['auc'])[0]:.2f}-{ci(bs[name]['auc'])[1]:.2f}]",
                          continue_recall=f"{int(decision[name][y == 1].sum())}/{y.sum()} "
                                          f"[{ci(bs[name]['continue_recall'])[0] * 100:.0f}-"
                                          f"{ci(bs[name]['continue_recall'])[1] * 100:.0f}%]",
                          false_continue=f"{int(decision[name][y == 0].sum())}/{(y == 0).sum()} "
                                         f"[{ci(bs[name]['false_continue'])[0] * 100:.0f}-"
                                         f"{ci(bs[name]['false_continue'])[1] * 100:.0f}%]",
                          crashed=f"{m['false_continue_crashed']}/{crashed.sum()}"))
    print(pd.DataFrame(table).to_string(index=False))

    # Paired differences: AUC and continue recall differences on the same bootstrap samples
    differences = {}
    for a, b in [('mlp', 'rule (remaining path)'), ('decision tree (depth 2)', 'rule (remaining path)'),
                 ('mlp', 'decision tree (depth 2)'), ('mlp', 'transformer'),
                 ('monotonic (few inputs)', 'mlp'), ('monotonic (few inputs)', 'rule (remaining path)'),
                 ('monotonic (all inputs)', 'mlp'), ('mlp (few inputs)', 'rule (remaining path)'),
                 ('mlp (few inputs)', 'monotonic (few inputs)')]:
        if a not in bs or b not in bs:
            continue
        fa = bs[a]['auc'] - bs[b]['auc']
        fd = bs[a]['continue_recall'] - bs[b]['continue_recall']
        differences[f'{a} - {b}'] = dict(auc=ci(fa), continue_recall=ci(fd))
        print(f'{a} - {b}: AUC difference {ci(fa)}, continue recall difference {ci(fd)}')

    tree = DecisionTreeClassifier(max_depth=2, min_samples_leaf=3, class_weight='balanced', random_state=0)
    tree_text = export_text(tree.fit(v['X'], y), feature_names=features)
    print('\nDecision tree (depth 2) on all training seeds:\n' + tree_text)

    (out / 'cv_results.json').write_text(json.dumps(dict(
        max_false_continue=MAX_FALSE_CONTINUE, threshold_method=THRESHOLD_METHOD, confidence_delta=CONFIDENCE_DELTA,
        bootstrap=BOOTSTRAP, models=results, paired_differences=differences, features=features),
        indent=1, default=float), encoding='utf-8')
    (out / 'decision_tree.txt').write_text(tree_text, encoding='utf-8')
    pd.DataFrame({'flight': tr.flight, 'seed': seed, 'density': tr.density, 'label': y, 'crashed': crashed,
                  **{f'{name} score': np.round(p, 3) for name, p in score.items()},
                  **{f'{name} decision': decision[name].astype(int) for name in MODELS}}).to_csv(
        out / 'cv_predictions.csv', index=False)


if __name__ == '__main__':
    main()
