"""Landing summary for the flights of the decision test (26.12).

Usage: python tools/measurement/landing_analysis.py <world.sdf> <flight folder> [<flight folder> ...]
For each flight: GNSS loss moment, the bridge rejection (if any) and how much the LiDAR and camera errors against the
ground truth had grown since the loss at that moment, the true landing point, the distance to the nearest tree
trunk, the largest tilt after landing (tip-over check) and whether PX4 switched to its own landing without position
(Descend).
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402


def trees(sdf):
    s = Path(sdf).read_text(encoding='utf-8')
    return np.array([list(map(float, re.search(r'<pose>([^<]*)</pose>', b).group(1).split()[:2]))
                     for b in re.findall(r'<include>.*?</include>', s, re.S) if 'Pine Tree' in b] or np.zeros((0, 2)))


def moment(log, pattern):
    m = re.search(pattern, log)
    return float(m.group(1)) if m else None


def error_growth(k, name, t0, t1):
    """odometry json (aligned with the ground truth at the start): change of the horizontal error from t0 to t1"""
    if not compat.exists(k, name):
        return None
    j = compat.load_odometry(k, name)
    if 't' not in j:
        return None
    t = np.array(j['t'])
    e = np.array(j['odom'])[:, :2] - np.array(j['truth'])[:, :2]
    i0, i1 = min(np.searchsorted(t, t0), len(t) - 1), min(np.searchsorted(t, t1), len(t) - 1)
    return float(np.linalg.norm(e[i1] - e[i0]))


def main():
    A = trees(sys.argv[1])
    for k in map(Path, sys.argv[2:]):
        decision = compat.read_text(k, 'decision.log')
        bridge = compat.read_text(k, 'odometry_bridge.log')
        u = ULog(str(compat.path(k, 'flight.ulg')))
        d = lambda n: u.get_dataset(n).data
        gt, ld, st = d('vehicle_local_position_groundtruth'), d('vehicle_land_detected'), d('vehicle_status')
        # t in decision.log is the PX4 time (s)
        tk = moment(decision, r'NORMAL > GNSS_LOSS t=([\d.]+)') or moment(decision, r'NORMAL > UNCERTAIN t=([\d.]+)')
        tr = moment(decision, r'> SAFE t=([\d.]+)')
        r = re.search(r'\[(\d+\.\d+)\] \[odometry_bridge\]: LiDAR diverged ([\d.]+) m', bridge)
        t_ulg = gt['timestamp'] / 1e6
        land = [t / 1e6 for t, l in zip(ld['timestamp'], ld['landed']) if l and tk and t / 1e6 > tk]
        tl = land[0] if land else t_ulg[-1]
        i = min(np.searchsorted(t_ulg, tl), len(t_ulg) - 1)
        x, y = gt['x'][i], gt['y'][i]  # x north, y east
        trunk = float(np.min(np.hypot(A[:, 1] - x, A[:, 0] - y))) if len(A) else float('nan')
        q = [gt[f'q[{j}]'] if f'q[{j}]' in gt else None for j in range(4)]
        tilt = None
        if q[0] is None:
            sa = d('vehicle_attitude_groundtruth')
            ta = sa['timestamp'] / 1e6
            w, a, b, c = (sa[f'q[{j}]'] for j in range(4))
            s = ta > tl
            tilt = float(np.degrees(np.arccos(np.clip(1 - 2 * (a[s] ** 2 + b[s] ** 2), -1, 1))).max()) if s.any() else None
        descend = bool(((st['timestamp'] / 1e6 > (tk or 0)) & (st['nav_state'] == 12)).any())  # NAVIGATION_STATE_DESCEND
        row = dict(flight=k.name, loss_t=tk, reject_t=tr, landing_time=round(tl - tk, 1) if tk else None,
                   landing_east=round(float(y), 2), landing_north=round(float(x), 2), from_home=round(math.hypot(x, y), 2),
                   to_trunk=round(trunk, 2), max_tilt=round(tilt, 1) if tilt is not None else None, descend=descend)
        if r and tk and tr:
            # json time is the simulation clock, t in decision.log the PX4 clock: both count from the simulation start
            row['reject_difference_m'] = float(r.group(2))
            row['reject_after_loss_s'] = round(tr - tk, 1)
            for a, f in (('lidar_error_growth', 'odometry.json'), ('camera_error_growth', 'camera_odometry.json')):
                h = error_growth(k, f, tk, tr)
                row[a] = round(h, 2) if h is not None else None
        print(json.dumps(row))


if __name__ == '__main__':
    main()
