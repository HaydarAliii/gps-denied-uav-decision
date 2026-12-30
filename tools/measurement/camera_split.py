"""Splits the visual odometry into the segments between losses and compares each segment with the ground truth
(in WSL, with env.sh loaded). With Odom/ResetCountdown on, the odometry restarts after each loss, so each segment is
aligned at its own start. The camera images around the loss moments are written to <folder>/loss_images.
Usage: python3 camera_split.py <flight folder> <world sdf>
"""
import json
import re
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402

k = Path(sys.argv[1])
trees = np.array([[float(a) for a in m.split()[:2]]
                  for m in re.findall(r'<pose>([^<]*)</pose>', Path(sys.argv[2]).read_text())[1:]])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(k / 'bag'), storage_id=''), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
ODOM, TRUTH, IMAGE = (compat.topic(types, n) for n in ('/camera_odom', '/ground_truth', '/camera/image/compressed'))
odom, truth, images = [], [], []
while r.has_next():
    name, data, _ = r.read_next()
    if name not in (ODOM, TRUTH, IMAGE):
        continue
    m = deserialize_message(data, get_message(types[name]))
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if name == IMAGE:
        images.append((t, bytes(m.data)))
        continue
    p, q = m.pose.pose.position, m.pose.pose.orientation
    s = (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, m.pose.covariance[0])
    (odom if name == ODOM else truth).append(s)
odom, truth = np.array(odom), np.array(truth)


def R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def true_position(t):
    return np.array([np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2, 3)])


lost = odom[:, 8] >= 9998
# Segment: consecutive messages without loss
segments, start = [], None
for i, kp in enumerate(lost):
    if not kp and start is None:
        start = i
    if (kp or i == len(odom) - 1) and start is not None:
        end = i if not kp else i - 1
        if end > start:
            segments.append((start, end))
        start = None
summary = []
for b, s in segments:
    od = odom[b:s + 1]
    G = np.column_stack([np.interp(od[:, 0], truth[:, 0], truth[:, j]) for j in (1, 2, 3)])
    i0 = min(np.searchsorted(truth[:, 0], od[0, 0]), len(truth) - 1)
    H = R(truth[i0, 4:8]) @ R(od[0, 4:8]).T
    E = (od[:, 1:4] - od[0, 1:4]) @ H.T + G[0]
    h = np.linalg.norm((E - G)[:, :2], axis=1)
    path = float(np.linalg.norm(np.diff(G[:, :2], axis=0), axis=1).sum())
    last = G[-1]
    summary.append(dict(start_s=round(float(od[0, 0]), 1), end_s=round(float(od[-1, 0]), 1), path_m=round(path, 1),
                        horizontal_rmse_m=round(float(np.sqrt((h ** 2).mean())), 3),
                        max_horizontal_m=round(float(h.max()), 3),
                        end_east_north_height=[round(float(v), 1) for v in last],
                        nearest_tree_at_end_m=round(float(np.hypot(trees[:, 0] - last[0], trees[:, 1] - last[1]).min()), 1)))
# Loss moments: transitions into loss
transitions = [i for i in range(1, len(odom)) if lost[i] and not lost[i - 1]]
losses = []
d = k / 'loss_images'
d.mkdir(exist_ok=True)
gt = np.array([g[0] for g in images]) if images else np.array([])
for n, i in enumerate(transitions):
    t = odom[i, 0]
    j = i
    while j < len(odom) and lost[j]:
        j += 1
    p = true_position(t)
    losses.append(dict(t_s=round(float(t), 1), duration_s=round(float(odom[min(j, len(odom) - 1), 0] - t), 2),
                       east_north_height=[round(float(v), 1) for v in p],
                       nearest_tree_m=round(float(np.hypot(trees[:, 0] - p[0], trees[:, 1] - p[1]).min()), 1)))
    for dt in (-1.0, 0.0):
        if len(gt):
            g = int(np.argmin(np.abs(gt - (t + dt))))
            (d / f'loss{n + 1}_{"before" if dt else "at"}.jpg').write_bytes(images[g][1])
s = dict(messages=len(odom), lost_messages=int(lost.sum()), loss_count=len(transitions), segments=summary,
         losses=losses)
print(json.dumps(s, indent=1))
json.dump(s, open(k / 'camera_segments.json', 'w'), indent=1)
