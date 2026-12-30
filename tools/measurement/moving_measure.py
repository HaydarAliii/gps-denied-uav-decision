"""Metrics of the flights with a LiDAR loss while moving. Times are counted from the start of the corruption
(simulation clock).
Usage: python moving_measure.py [logs folder] [results.csv]
"""
import csv
import re
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402


def flight(p):
    c = re.search(r't=([\d.]+) loss=([\d.]+) s shift=([\d.]+)', compat.read_text(p, 'corruptor.log'))
    if not c:
        return dict(flight=p.name, note='corruption did not start')
    tb, loss, shift = map(float, c.groups())
    bridge = compat.read_text(p, 'odometry_bridge.log')
    ret = re.findall(r'returning odometry (accepted|REJECTED): ([\d.]+) s lost, PX4 estimate difference ([\d.infa]+)',
                     bridge)
    u = ULog(str(compat.path(p, 'flight.ulg')))
    d = lambda n: u.get_dataset(n).data
    s = lambda x: x['timestamp'] / 1e6 - tb
    gt, lp, v, a, g, f, ev = (d(n) for n in ('vehicle_local_position_groundtruth', 'vehicle_local_position',
                                              'vehicle_status', 'actuator_armed', 'sensor_gnss',
                                              'estimator_status_flags', 'vehicle_visual_odometry'))
    t = s(gt)
    disarm = next((x for x, q in zip(s(a), a['armed']) if x > 0 and q == 0), t[-1])
    at = lambda k, when: float(np.interp(when, t, gt[k]))
    e = np.column_stack([np.interp(t, s(lp), lp[k]) - gt[k] for k in 'xy'])
    drift = np.linalg.norm(e - e[(t > -0.5) & (t < 0)].mean(0), axis=1)  # error added by the PX4 estimate after the loss
    air = (t > 0) & (t < disarm)
    h = -(gt['z'] - gt['z'][:50].mean())
    ground = np.flatnonzero(air & (h < 0.1))
    i = ground[0] if len(ground) else np.flatnonzero(air)[-1]
    descend = next((x for x, m in zip(s(v), v['nav_state']) if x > 0 and m == 12), None)  # Descend
    gnss = (f['cs_gnss_pos'] == 1) | (f['cs_gnss_vel'] == 1)
    rnd = lambda x, n=2: None if x is None else round(float(x), n)
    speed = np.hypot(gt['vx'], gt['vy'])
    first = (t > 0) & (t < loss + 2)
    j = np.flatnonzero(first)[speed[first].argmin()]
    stop = dict(min_speed_ms=rnd(speed[j]), min_speed_s=rnd(t[j], 1),
                stopping_distance_m=rnd(np.hypot(gt['x'][j] - at('x', 0), gt['y'][j] - at('y', 0)), 1),
                loss_to_ground_m=rnd(np.hypot(gt['x'][i] - at('x', 0), gt['y'][i] - at('y', 0)), 1))
    return dict(**stop, flight=p.name, shift_m=shift, ret='/'.join(x[0] for x in ret) or 'none',
                bridge_difference_m=ret[0][2] if ret else None, bridge_loss_s=ret[0][1] if ret else None,
                loss_start_east_m=rnd(at('y', 0)), loss_start_speed_ms=rnd(np.hypot(at('vx', 0), at('vy', 0))),
                speed_at_return_ms=rnd(np.hypot(at('vx', loss), at('vy', loss))),
                estimate_error_at_return_m=rnd(np.interp(loss, t, drift)), max_estimate_error_m=rnd(drift[air].max()),
                descend_s=rnd(descend, 1), failsafe=int(v['failsafe'][s(v) > 0].max()),
                max_east_m=rnd(gt['y'][air].max()), max_sideways_m=rnd(np.abs(gt['x'][air]).max()),
                ground_east_m=rnd(gt['y'][i]), ground_north_m=rnd(gt['x'][i]),
                touchdown_speed_ms=rnd(gt['vz'][max(i - 5, 0):i + 1].max()),
                gnss_last_use_s=rnd(s(f)[gnss][-1], 1), gnss_fix_after=int(g['fix_type'][s(g) > 0].max()),
                foreign_position_messages=int((ev['pose_frame'] != 2).sum()))


if __name__ == '__main__':
    root = Path(sys.argv[1] if len(sys.argv) > 1 else 'bridge_tests/protected')
    S = [flight(p) for p in sorted(root.glob('*hareketli*_kayma_*')) if compat.exists(p, 'flight.ulg')]
    for x in S:
        print('\n'.join(f'{k:28s} {w}' for k, w in x.items()), '\n')
    if len(sys.argv) > 2:
        with open(sys.argv[2], 'w', newline='', encoding='utf-8') as fo:
            w = csv.DictWriter(fo, fieldnames=list(S[0]))
            w.writeheader()
            w.writerows(S)
