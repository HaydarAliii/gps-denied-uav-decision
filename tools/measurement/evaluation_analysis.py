"""Stage 6 analysis (29.12.2026, 2209-A): the primary analysis is in R (evaluation_clmm.R), here the sensitivity
and secondary tests, the Holm correction and the safety condition. Only scenarios flown by all three methods are
used (paired).
Usage: ~/gp_ml/bin/python evaluation_analysis.py <results.csv> <clmm.csv> <output.json>
"""
import json
import sys

import numpy as np
import pandas as pd
from scipy import stats

M = ['conservative', 'rule', 'edge_ai']
PAIRS = [('edge_ai', 'conservative'), ('edge_ai', 'rule'), ('rule', 'conservative')]


def holm(p):
    p = np.asarray(p, float); o = np.argsort(p); m = len(p); d = np.empty(m); top = 0.0
    for i, j in enumerate(o):
        top = max(top, min(1.0, (m - i) * p[j])); d[j] = top
    return d.tolist()


def cochran_q(x):
    x = np.asarray(x, int); k = x.shape[1]; c = x.sum(0); r = x.sum(1); n = x.sum()
    num = (k - 1) * (k * (c ** 2).sum() - n ** 2); den = k * n - (r ** 2).sum()
    q = num / den if den else 0.0
    return float(q), float(stats.chi2.sf(q, k - 1)) if den else 1.0


def mcnemar(a, b):
    b01, b10 = int(((a == 1) & (b == 0)).sum()), int(((a == 0) & (b == 1)).sum())
    n = b01 + b10
    return b01, b10, (float(stats.binomtest(b01, n, 0.5).pvalue) if n else 1.0)


def main():
    d = pd.read_csv(sys.argv[1])
    t = d.pivot_table(index='scenario', columns='method', values='level', aggfunc='first').dropna()
    t = t[[m for m in M if m in t]]
    full = d[d.scenario.isin(t.index)]
    r = {'scenarios': int(len(t)), 'flights': int(len(full))}
    r['distribution'] = {m: {str(b): int((t[m] == b).sum()) for b in (4, 3, 2, 1)} for m in t}
    r['median_level'] = {m: float(t[m].median()) for m in t}
    r['decision_reason'] = {m: full[full.method == m].reason.value_counts().to_dict() for m in M}
    ks = full[full.decision_time_s.notna()]
    r['median_decision_time_s'] = {m: float(ks[ks.method == m].decision_time_s.median()) for m in M
                                   if (ks.method == m).any()}

    # Primary: clmm (R). Holm is applied to the three pairwise method comparisons.
    try:
        c = pd.read_csv(sys.argv[2])
    except (FileNotFoundError, pd.errors.EmptyDataError):
        c = pd.DataFrame()
    primary = []
    for a, b in (PAIRS if 'reference' in c.columns else []):
        s = c[(c.reference == b) & (c.term == a)]
        if len(s):
            s = s.iloc[0]
            primary.append(dict(comparison=f'{a} - {b}', odds_ratio=s.odds_ratio, lower95=s.lower95,
                                upper95=s.upper95, p=s.p))
    for x, ph in zip(primary, holm([x['p'] for x in primary])):
        x['p_holm'] = ph
    r['primary_clmm'] = primary
    r['scenario_sd'] = float(c.scenario_sd.iloc[0]) if len(c) else None

    # Sensitivity: Friedman and Wilcoxon signed rank
    if len(t) < 2:
        print(json.dumps(r, indent=2))
        return
    f = stats.friedmanchisquare(*[t[m] for m in M])
    r['friedman'] = {'statistic': float(f.statistic), 'p': float(f.pvalue)}
    w = []
    for a, b in PAIRS:
        diff = t[a] - t[b]
        p = float(stats.wilcoxon(t[a], t[b], zero_method='wilcox').pvalue) if (diff != 0).any() else 1.0
        w.append(dict(comparison=f'{a} - {b}', better=int((diff > 0).sum()), worse=int((diff < 0).sum()),
                      equal=int((diff == 0).sum()), p=p))
    for x, ph in zip(w, holm([x['p'] for x in w])):
        x['p_holm'] = ph
    r['wilcoxon'] = w

    # Secondary yes-no outcomes: arrival (4), failed flight (1). Cochran Q and McNemar, Holm.
    for name, value in (('arrival', 4), ('failed', 1)):
        x = (t[M] == value).astype(int)
        q, pq = cochran_q(x.to_numpy())
        pairs = []
        for a, b in PAIRS:
            n01, n10, p = mcnemar(x[a].to_numpy(), x[b].to_numpy())
            pairs.append(dict(comparison=f'{a} - {b}', only_first=n01, only_second=n10, p=p))
        for z, ph in zip(pairs, holm([z['p'] for z in pairs])):
            z['p_holm'] = ph
        r[name] = {'rate': {m: float(x[m].mean()) for m in M}, 'cochran_q': q, 'p': pq, 'mcnemar': pairs}

    # Safety condition (descriptive): difference in failed flight rate, Edge AI minus conservative, 95% bootstrap
    # interval over scenarios (2000). Condition: the difference must not exceed 5 percentage points.
    fa = (t.edge_ai == 1).astype(int).to_numpy() - (t.conservative == 1).astype(int).to_numpy()
    g = np.random.default_rng(0)
    bs = [fa[g.integers(0, len(fa), len(fa))].mean() for _ in range(2000)]
    r['safety'] = {'difference_pp': float(100 * fa.mean()), 'lower95': float(100 * np.percentile(bs, 2.5)),
                   'upper95': float(100 * np.percentile(bs, 97.5)), 'limit_pp': 5.0}
    json.dump(r, open(sys.argv[3], 'w'), indent=2)
    print(json.dumps(r, indent=2))


if __name__ == '__main__':
    main()
