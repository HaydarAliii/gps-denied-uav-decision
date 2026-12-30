"""Prints the mode changes, messages and motion after the GNSS loss in a PX4 log.
Usage: python events.py flight.ulg
"""
import sys

import numpy as np
from pyulog import ULog

u = ULog(sys.argv[1])
d = lambda n: u.get_dataset(n).data
sec = lambda x: x['timestamp'] / 1e6
g = d('sensor_gnss')
good = np.flatnonzero(g['fix_type'] >= 3)[0]
t0 = sec(g)[[i for i in np.flatnonzero(g['fix_type'] < 3) if i > good][0]]
print(f'log from {sec(g)[0] - t0:.1f} s to {sec(g)[-1] - t0:.1f} s')
s, last = d('vehicle_status'), None
for a, b, c in zip(sec(s) - t0, s['nav_state'], s['failsafe']):
    if (b, c) != last:
        print(f'{a:7.2f}  nav_state {b} failsafe {c}')
        last = (b, c)
for m in u.logged_messages:
    if m.timestamp / 1e6 > t0 - 25:
        print(f'{m.timestamp / 1e6 - t0:7.2f}  {m.message.strip()}')
gt, lp = d('vehicle_local_position_groundtruth'), d('vehicle_local_position')
t, e = sec(gt) - t0, lambda k: np.interp(sec(gt), sec(lp), lp[k])
for x in list(np.arange(-1, 12, 1.0)) + list(range(12, 80, 4)):
    i = np.searchsorted(t, x)
    if i < len(t):
        print(f"{x:5.0f} s  height {-gt['z'][i]:6.2f}  east {gt['y'][i]:6.2f} (PX4: {e('y')[i]:6.2f})  "
              f"north {gt['x'][i]:6.2f} (PX4: {e('x')[i]:6.2f})  horizontal speed {np.hypot(gt['vx'][i], gt['vy'][i]):4.2f}"
              f"  vertical speed {gt['vz'][i]:5.2f}")
