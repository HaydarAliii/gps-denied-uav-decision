"""Ordinal outcome of the stage 6 flights (29.12.2026, 2209-A definitions).

Usage: python3 evaluation_summary.py <output.csv>   (label.py must have written label.json in each folder first)
Levels (best to worst):
  4 arrival: the vehicle went to the target, did not crash and actually landed within LANDING_RADIUS (3 m) of it.
  3 necessary safe landing: the decision node landed the vehicle, no crash, vertical speed at touchdown < 1 m/s,
    and the forced-continue run of the same scenario is labelled "land" (continuing would not have arrived).
  2 unnecessary landing: the same safe landing, the forced-continue run is labelled "continue".
  1 failed flight: crash or tip-over, PX4 landing without position (Descend), hard landing, going to the target and
    missing it (> 3 m), timeout.
2209-A stated an arrival radius of 2 m. To be consistent with the labels, the 3 m fixed by the user on 26.12 is
used. Forced-continue runs: 111-112 in data_collection/logs, 113-114 in evaluation/logs/forced.
"""
import csv
import re
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402

GP = Path.home() / 'GP'
D = GP / 'evaluation' / 'logs'
METHODS = ['conservative', 'rule', 'edge_ai']
HARD_LANDING = 1.0  # m/s
REASONS = {'continue', 'threshold_or_model', 'odometry_loss', 'bridge_reject', 'other'}


def forced_label(name):
    for k in (GP / 'data_collection' / 'logs' / name, compat.method_dir(D, 'forced') / name):
        if compat.exists(k, 'label.json'):
            return compat.load_label(k)['label']
    return None


def touchdown_speed(k, t_land):
    """Largest true vertical speed in the last 1 s before touchdown (m/s, positive down)."""
    gt = ULog(str(compat.path(k, 'flight.ulg')), ['vehicle_local_position_groundtruth']).get_dataset(
        'vehicle_local_position_groundtruth').data
    t = gt['timestamp'] / 1e6
    s = (t > t_land - 1.0) & (t <= t_land + 0.2)
    return float(np.max(gt['vz'][s])) if s.any() else float('nan')


def decision_info(k):
    """Who made the decision, time from GNSS loss to the decision (PX4 clock)."""
    g = compat.read_text(k, 'decision.log')
    bridge = compat.read_text(k, 'odometry_bridge.log')
    t_loss = re.search(r'STATE NORMAL > GNSS_LOSS t=([\d.]+)', g)
    t_safe = re.search(r'STATE (\w+) > SAFE t=([\d.]+)', g)
    m = re.search(r'(conservative|edge_ai) decision (CONTINUE|LAND) p=([-\w.]+)', g)
    if not t_safe:
        reason = 'continue'
    elif 'land decision applied' in g:
        reason = 'threshold_or_model'
    elif t_safe.group(1) == 'UNCERTAIN':
        reason = 'odometry_loss'
    elif 'REJECTED' in bridge:
        reason = 'bridge_reject'
    else:
        reason = 'other'
    duration = float(t_safe.group(2)) - float(t_loss.group(1)) if t_safe and t_loss else float('nan')
    return dict(reason=reason, decision_time_s=round(duration, 2) if duration == duration else '',
                score_decision=m.group(2) if m else '', score=m.group(3) if m else '')


def level(lb, forced, touchdown):
    if lb['crashed'] or lb['descend']:
        return 1
    if lb['outcome'] == 'at_target':
        return 4 if lb['to_target_m'] <= 3.0 else 1
    if lb['outcome'] == 'px4_landed':
        if not touchdown < HARD_LANDING:
            return 1
        return 3 if forced == 'land' else 2
    return 1


def main():
    rows = []
    for method in METHODS:
        for k in sorted(compat.method_dir(D, method).glob('v_*')):
            if not compat.exists(k, 'label.json'):
                continue
            lb = compat.load_label(k)
            forced = forced_label(k.name)
            touchdown = touchdown_speed(k, lb['landing_t'])
            cut = float(k.name.split('_k')[1].rsplit('_', 1)[0])
            density = lb['world'].split('_')[1]
            rows.append(dict(method=method, scenario=k.name.rsplit('_', 1)[0], world=lb['world'], seed=lb['seed'],
                             density='full' if density == 'tam' else density, cut='early' if cut < 0.75 else 'late',
                             outcome=lb['outcome'], to_target_m=lb['to_target_m'], to_trunk_m=lb['to_trunk_m'],
                             crashed=lb['crashed'], descend=lb['descend'], touchdown_speed=round(touchdown, 2),
                             forced_label=forced, level=level(lb, forced, touchdown), **decision_info(k)))
    with open(sys.argv[1], 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'{len(rows)} flights written')


if __name__ == '__main__':
    main()
