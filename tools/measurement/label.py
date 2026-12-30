"""Label of a data flight (stage 5b, 26.12.2026).

Usage: python3 tools/measurement/label.py <flight folder> [<flight folder> ...]
In the forced-continue run the vehicle tried to reach the target. Label "continue": the vehicle reached the target
(PX4 did not start its own landing), did not crash and actually landed within LANDING_RADIUS m of the target.
Otherwise "land".
Crash: during the flight the body tilt exceeded CRASH_TILT degrees (tipping over or catching a branch).
Prints one JSON line per flight and writes label.json into the folder.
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

LANDING_RADIUS = 3.0  # m, user decision (26.12, fixed after the pilot)
CRASH_TILT = 45.0     # degrees. Braking at 4 m/s the tilt stays below about 25 degrees


def main():
    for k in map(Path, sys.argv[1:]):
        w = compat.load_world(k)
        m = re.search(r'RESULT (\w+)', compat.read_text(k, 'run.log'))
        outcome = m.group(1) if m else 'none'
        u = ULog(str(compat.path(k, 'flight.ulg')))
        data = lambda n: u.get_dataset(n).data
        gt = data('vehicle_local_position_groundtruth')
        ld = data('vehicle_land_detected')
        st = data('vehicle_status')
        at = data('vehicle_attitude_groundtruth')
        t_gt = gt['timestamp'] / 1e6

        # GNSS loss moment: from the PX4 log (GNSS drops), not from the bridge input
        gn = data('vehicle_gnss') if any(x.name == 'vehicle_gnss' for x in u.data_list) else None
        t_cut = None
        if gn is not None:
            fix = gn['fix_type'] if 'fix_type' in gn else gn['receiver.fix_type']
            ok = np.where(fix >= 3)[0]
            if len(ok):
                t_cut = float(gn['timestamp'][ok[-1]] / 1e6)

        airborne = np.where(-gt['z'] > 2.0)[0]
        t_takeoff = t_gt[airborne[0]] if len(airborne) else t_gt[0]
        landed = [t / 1e6 for t, l in zip(ld['timestamp'], ld['landed']) if l and t / 1e6 > t_takeoff + 5]
        t_land = landed[0] if landed else t_gt[-1]
        i = min(np.searchsorted(t_gt, t_land), len(t_gt) - 1)
        north, east = float(gt['x'][i]), float(gt['y'][i])
        to_target = math.hypot(north - w['target_north'], east - w['target_east'])

        qw, a, b, c = (at[f'q[{j}]'] for j in range(4))
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (a ** 2 + b ** 2), -1, 1)))
        flying = (at['timestamp'] / 1e6 > t_takeoff) & (at['timestamp'] / 1e6 < t_land + 10)
        max_tilt = float(tilt[flying].max()) if flying.any() else float('nan')
        crashed = max_tilt > CRASH_TILT

        A = np.array(w['trees']) if w['trees'] else np.zeros((0, 2))  # east, north
        trunk = float(np.min(np.hypot(A[:, 0] - east, A[:, 1] - north))) if len(A) else float('nan')
        descend = bool(((st['timestamp'] / 1e6 > (t_cut or 0)) & (st['nav_state'] == 12)).any())

        go_on = outcome == 'at_target' and not crashed and not descend and to_target <= LANDING_RADIUS
        row = dict(flight=k.name, world=w['name'], density=w['density'], seed=w['seed'], path_m=w['path_m'],
                   outcome=outcome, cut_t=round(t_cut, 2) if t_cut else None, landing_t=round(t_land, 2),
                   to_target_m=round(to_target, 2), to_trunk_m=round(trunk, 2), max_tilt_deg=round(max_tilt, 1),
                   crashed=crashed, descend=descend, label='continue' if go_on else 'land')
        (k / 'label.json').write_text(json.dumps(row), encoding='utf-8')
        print(json.dumps(row))


if __name__ == '__main__':
    main()
