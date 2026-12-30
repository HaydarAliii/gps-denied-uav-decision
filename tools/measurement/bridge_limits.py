"""Tests the inlier ratio limit of the bridge and the uncertainty it reports to PX4 on the recorded flights.
Usage (in the GP folder): python tools/measurement/bridge_limits.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402

FLOOR = 0.1  # odometry_bridge.cpp min_std [m]


def read(p):
    d = compat.load_odometry(p)
    b = np.array(d['info'])
    t = np.array(d['t'])
    h = np.linalg.norm((np.array(d['odom']) - np.array(d['truth']))[:, :2], axis=1)
    return t, h, np.array(d['covariance']), b


healthy = sorted(Path('lidar_odometry/logs').glob('rota_*')) + sorted(Path('gnss_denied_flight/logs').glob('gpssiz_*'))
S = [read(p) for p in healthy]
ratio = np.concatenate([b[:, 2] for *_, b in S])
print(f'Healthy flights {len(S)}, scans {len(ratio)}, lost {sum(int(b[:, 1].sum()) for *_, b in S)}')
print('inlier ratio: min %.3f, 0.1%% %.3f, 1%% %.3f, median %.3f' % (ratio.min(), *np.percentile(ratio, [.1, 1, 50])))
print('minimum per flight:', np.round(sorted(b[:, 2].min() for *_, b in S), 3))

t, h, kv, b = read(Path('lidar_odometry/invalid/rota_1_agaca_inis'))
hb = np.interp(b[:, 0], t, h)
t1 = t[np.flatnonzero(h > 1)[0]]
bad = b[:, 0] >= t1
print(f'\nCrash: the error passed 1 m at t={t1 - t[0]:.1f} s, then {bad.sum()} scans, {int(b[bad, 1].sum())} lost, '
      f'largest error {h.max():.1f} m')
print('inlier ratio after the crash: max %.3f, median %.3f' % (b[bad, 2].max(), np.median(b[bad, 2])))
print('crash moment (t-t1, error, lost, inlier ratio):')
for i in np.flatnonzero(np.abs(b[:, 0] - t1) < 1.2):
    print('  %+.1f  %.2f  %d  %.3f' % (b[i, 0] - t1, hb[i], b[i, 1], b[i, 2]))
print('\nlimit  needless rejects in healthy %  rejects in crash %  s from 1 m to the first reject')
for s in (.15, .20, .22, .23, .24, .25, .26, .28, .30, .35):
    r = (b[:, 2] < s) | (b[:, 1] > 0)
    first = b[r & (b[:, 0] > t1 - 3), 0]
    print('%.2f  %.2f  %.1f  %s' % (s, 100 * (ratio < s).mean(), 100 * r[bad].mean(),
                                    round(first[0] - t1, 1) if len(first) else 'none'))

kv = np.concatenate([k for _, _, k, _ in S])
hh = np.concatenate([h for _, h, _, _ in S])
print('\nRTAB-Map std [m]: median %.3f, 99%% %.3f, max %.3f' % tuple(np.sqrt([np.median(kv), np.percentile(kv, 99),
                                                                               kv.max()])))
print('scans at the floor %.1f%%' % (100 * (kv <= FLOOR ** 2).mean()))
print('true horizontal error [m]: median %.2f, 95%% %.2f, max %.2f, above 0.1 m %.0f%%' %
      (np.median(hh), np.percentile(hh, 95), hh.max(), 100 * (hh > FLOOR).mean()))
print('std vs true error (Spearman): %.2f' % np.corrcoef(np.argsort(np.argsort(kv)), np.argsort(np.argsort(hh)))[0, 1])
