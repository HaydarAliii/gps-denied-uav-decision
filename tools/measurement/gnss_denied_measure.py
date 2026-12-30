"""Metrics of the GNSS-denied flights and a check that PX4 really did not use GNSS.
Usage: python gnss_denied_measure.py <logs folder> [results.csv]
"""
import csv
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402


def flight(p, target=40.0):
    u = ULog(str(compat.path(p, 'flight.ulg')))
    d = lambda n: u.get_dataset(n).data
    sec = lambda x: x['timestamp'] / 1e6
    g = d('sensor_gnss')
    good = np.flatnonzero(g['fix_type'] >= 3)[0]
    t0 = next(sec(g)[i] for i in np.flatnonzero(g['fix_type'] < 3) if i > good)
    f, v, a = d('estimator_status_flags'), d('vehicle_status'), d('actuator_armed')
    gt, lp = d('vehicle_local_position_groundtruth'), d('vehicle_local_position')
    t = sec(gt) - t0
    z0 = gt['z'][t < t[0] + 3].mean()
    h = -(gt['z'] - z0)
    disarm = next((x - t0 for x, q in zip(sec(a), a['armed']) if x > t0 and q == 0), t[-1])
    # Last effect of GNSS: the last moment EKF2 used GNSS position or velocity
    gnss = (f['cs_gnss_pos'] == 1) | (f['cs_gnss_vel'] == 1)
    last_gnss = sec(f)[gnss][-1] - t0
    air = (t > 0) & (t < disarm)
    e = np.column_stack([np.interp(sec(gt), sec(lp), lp[k]) - gt[k] for k in 'xy'])
    before = (t > -5) & (t < 0)
    error = np.linalg.norm(e - e[before].mean(0), axis=1)[air]
    fix_after = g['fix_type'][sec(g) > t0 + 0.2].max()
    B = np.hypot(gt['x'], gt['y'] - target)[air]
    ground = np.flatnonzero(air & (h < 0.1))
    i = ground[0] if len(ground) else np.flatnonzero(air)[-1]
    path = np.linalg.norm(np.diff(np.column_stack([gt['x'][air], gt['y'][air]]), axis=0), axis=1).sum()
    ev = d('vehicle_visual_odometry')
    # The bridge publishes with pose_frame 2 (FRD). Any other frame means a second source is leaking into PX4.
    foreign = int((ev['pose_frame'] != 2).sum())
    return dict(flight=p.name, foreign_position_messages=foreign, gnss_fix_after=int(fix_after),
                gnss_last_use_s=round(float(last_gnss), 1),
                lidar_in_use=bool((f['cs_ev_pos'][sec(f) > t0 + 7] == 1).all()),
                failsafe=int(v['failsafe'][sec(v) > t0].max()), gnss_free_time_s=round(float(disarm), 1),
                gnss_free_path_m=round(float(path), 1), closest_to_target_m=round(float(B.min()), 2),
                landing_error_m=round(float(np.hypot(gt['x'][i], gt['y'][i])), 2),
                max_position_error_m=round(float(error.max()), 2),
                touchdown_speed_ms=round(float(gt['vz'][max(i - 5, 0):i + 1].max()), 2))


s = [flight(p) for p in sorted(Path(sys.argv[1]).iterdir()) if compat.exists(p, 'flight.ulg')]
for x in s:
    print(x)
if len(sys.argv) > 2:
    with open(sys.argv[2], 'w', newline='', encoding='utf-8') as fo:
        w = csv.DictWriter(fo, fieldnames=list(s[0]))
        w.writeheader()
        w.writerows(s)
