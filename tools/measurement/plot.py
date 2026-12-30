"""Baseline figure: plain PX4 and MRS (Task 3, K0) at GNSS loss.
Usage (in the GP folder): python tools/measurement/plot.py baseline/images/baseline.png
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from pyulog import ULog  # noqa: E402

RED, BLUE = '#C8401A', '#1F6F78'


def series(path):
    u = ULog(str(path))
    names = {x.name for x in u.data_list}
    d = lambda n: u.get_dataset(n).data
    g = d('sensor_gnss' if 'sensor_gnss' in names else 'sensor_gps')
    tg = g['timestamp'] / 1e6
    good = np.flatnonzero(g['fix_type'] >= 3)[0]
    t0 = next(tg[i] for i in np.flatnonzero(g['fix_type'] < 3) if i > good)
    gt = d('vehicle_local_position_groundtruth')
    t = gt['timestamp'] / 1e6
    return t - t0, gt['y'], -(gt['z'] - gt['z'][t < t[0] + 3].mean())


def logs(root, pattern):
    """Flight logs under their current name, or under the name used before 30.12.2026."""
    return sorted(Path(root).glob(f'{pattern}/flight.ulg')) or sorted(Path(root).glob(f'{pattern}/ucus.ulg'))


fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.4))
for root, prefix, colour, name in [('task3_performance_experiments/logs', 'K0', RED, 'MRS'),
                                   ('baseline/logs', 'PX4', BLUE, 'plain PX4')]:
    for i, p in enumerate(logs(root, f'{prefix}_asili_*')):
        t, _, h = series(p)
        m = (t > -2) & (t < 26)
        a.plot(t[m], h[m], color=colour, lw=1.5, label=name if i == 0 else None)
    for i, p in enumerate(logs(root, f'{prefix}_rota_*')):
        t, y, h = series(p)
        m = (t > -6) & (t < 30)
        b.plot(y[m], h[m], color=colour, lw=1.5, label=name if i == 0 else None)
a.axvline(0, color='0.4', lw=0.8, ls='--')
a.set(title='Hovering', xlabel='time since GNSS loss (s)', ylabel='height above ground (m)')
for x, s in ((20, 'GNSS lost'), (40, 'target')):
    b.axvline(x, color='0.4', lw=0.8, ls='--')
    b.text(x + 0.4, 0.3, s, fontsize=9, color='0.3')
b.set(title='Route (4 m/s)', xlabel='distance east of the take-off point (m)', ylabel='height above ground (m)')
for x in (a, b):
    x.grid(alpha=0.3)
    x.legend(loc='upper right' if x is a else 'lower left')
fig.tight_layout()
Path(sys.argv[1]).parent.mkdir(parents=True, exist_ok=True)
fig.savefig(sys.argv[1], dpi=170)
