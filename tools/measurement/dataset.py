"""Stage 5b dataset (28.12.2026): extracts the model inputs from the logs of the data flights.

Usage (in WSL, with env.sh loaded): python3 dataset.py <output folder> <flight folder> [<flight folder> ...]

The model decides after GNSS is lost, at the end of the fixed wait of the decision node. The inputs only come from
information available on the vehicle: the bridge topic /model_input (bag) and the PX4 position estimate
(flight.ulg). The Gazebo ground truth, the forest density and the seed are not inputs, they are only written for
labelling and grouping.

Outputs:
  features.csv   one row per flight: summary features (decision tree and MLP), label, seed, split
  sequences.npz  one fixed-length sequence per flight: from BEFORE s before the loss to WINDOW s after, 0.1 s step
                 (small transformer). Channel names in CHANNELS.
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import rosbag2_py
from pyulog import ULog
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32MultiArray

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402

INPUT_NAMES = compat.INPUT_NAMES  # same order as odometry_bridge.cpp INPUT_NAMES
WINDOW = 4.0    # s, max_wait of the decision node. The model decides at the end of this time
BEFORE = 10.0   # s, with GNSS before the loss (quality of the camera-LiDAR alignment)
STEP = 0.1      # s, LiDAR scan interval
# Channels used in the sequence and the summaries. structural_distribution is not filled by RTAB-Map (always 0),
# gnss_ok and gnss_lost_time carry the loss moment, t is the time itself.
CHANNELS = ['state', 'lost', 'inlier_ratio', 'variance', 'structural_complexity', 'icp_correspondences', 'local_map',
            'camera_diff', 'camera_ok', 'eph', 'speed']
SUMMARY = ['inlier_ratio', 'variance', 'structural_complexity', 'icp_correspondences', 'local_map', 'camera_diff',
           'speed']
TEST_SEEDS = {111, 112}  # 28.12: 105-106 were used once as test, now in training


def read_inputs(flight):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(flight / 'bag'), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    name = compat.topic({t.name for t in r.get_all_topics_and_types()}, '/model_input')
    r.set_filter(rosbag2_py.StorageFilter(topics=[name]))
    rows = []
    while r.has_next():
        _, data, _ = r.read_next()
        rows.append(list(deserialize_message(data, Float32MultiArray).data))
    return pd.DataFrame(np.array(rows, dtype=float), columns=INPUT_NAMES)


def loss_moment(g):
    """GNSS loss moment on the bridge clock: the first scan where gnss_ok drops from 1 to 0."""
    d = np.where((g['gnss_ok'].values[:-1] == 1) & (g['gnss_ok'].values[1:] == 0))[0]
    if not len(d):
        return None
    i = d[0] + 1
    return float(g['t'].iloc[i] - g['gnss_lost_time'].iloc[i])


def remaining_path(world, north, east):
    """Path left along the route from the PX4 estimated position to the target. Route: start, waypoint, target."""
    a = np.array([world['wp_north'], world['wp_east']])
    h = np.array([world['target_north'], world['target_east']])
    p = np.array([north, east])
    s = float(p @ a / (a @ a))  # progress on the first leg, past 1 the waypoint has been passed
    if s < 1.0:
        return float(np.linalg.norm(a - p) + np.linalg.norm(h - a))
    return float(np.linalg.norm(h - p))


def px4_position(flight, t_cut):
    u = ULog(str(compat.path(flight, 'flight.ulg')), ['vehicle_local_position'])
    lp = u.get_dataset('vehicle_local_position').data
    i = min(np.searchsorted(lp['timestamp'] / 1e6, t_cut), len(lp['timestamp']) - 1)
    return float(lp['x'][i]), float(lp['y'][i])


def slope(t, y):
    return float(np.polyfit(t, y, 1)[0]) if len(t) > 2 and np.ptp(t) > 0 else 0.0


def process(flight):
    lb = compat.load_label(flight)
    world = compat.load_world(flight)
    g = read_inputs(flight)
    t0 = loss_moment(g)
    if t0 is None or lb['cut_t'] is None:
        return None, None, 'no GNSS loss found'
    t = g['t'].values - t0
    if t[-1] < WINDOW:
        return None, None, f'only {t[-1]:.1f} s recorded after the loss'
    before, win = g[(t >= -BEFORE) & (t < 0)], g[(t >= 0) & (t <= WINDOW)]
    tw = t[(t >= 0) & (t <= WINDOW)]

    north, east = px4_position(flight, lb['cut_t'])
    f = dict(flight=flight.name, seed=lb['seed'], density=lb['density'],
             split='test' if lb['seed'] in TEST_SEEDS else 'train', label=int(lb['label'] == 'continue'),
             crashed=lb['crashed'], to_target_m=lb['to_target_m'], remaining_path_m=remaining_path(world, north, east))
    for k in SUMMARY:
        f[f'{k}_before'] = before[k].mean()
        f[f'{k}_mean'] = win[k].mean()
        f[f'{k}_min'] = win[k].min()
        f[f'{k}_max'] = win[k].max()
        f[f'{k}_last'] = win[k].iloc[-1]
        f[f'{k}_slope'] = slope(tw, win[k].values)
    f['lost_rate'] = win['lost'].mean()
    f['reject_rate'] = (win['state'] == 2).mean()
    f['camera_ok_last'] = win['camera_ok'].iloc[-1]
    f['eph_last'] = win['eph'].iloc[-1]
    f['remaining_time_s'] = f['remaining_path_m'] / max(f['speed_before'], 0.1)

    # Sequence on a fixed grid. Where there is no record (loss very close to the start) the first value is repeated.
    grid = np.arange(-BEFORE, WINDOW + STEP / 2, STEP)
    seq = np.stack([np.interp(grid, t, g[k].values) for k in CHANNELS], axis=1).astype(np.float32)
    return f, seq, None


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rows, seqs, names = [], [], []
    for flight in sorted(map(Path, sys.argv[2:])):
        if not compat.exists(flight, 'label.json'):
            continue
        f, seq, error = process(flight)
        if error:
            print(f'{flight.name}: skipped, {error}', file=sys.stderr)
            continue
        rows.append(f)
        seqs.append(seq)
        names.append(flight.name)
    df = pd.DataFrame(rows)
    df.to_csv(out / 'features.csv', index=False, float_format='%.5g')
    np.savez_compressed(out / 'sequences.npz', X=np.stack(seqs), flight=np.array(names), channels=np.array(CHANNELS),
                        label=df['label'].values, seed=df['seed'].values, step=STEP, before=BEFORE, window=WINDOW)
    print(f'{len(df)} flights, {int(df.label.sum())} continue, {df.shape[1]} columns, sequences {np.stack(seqs).shape}')


if __name__ == '__main__':
    main()
