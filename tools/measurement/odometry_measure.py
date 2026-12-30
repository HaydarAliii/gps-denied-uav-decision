"""Compares the LiDAR odometry with the Gazebo ground truth (in WSL, with env.sh loaded).
Usage: python3 odometry_measure.py <flight folder> [camera]     Output: <folder>/odometry.json
camera: the visual odometry (/camera_odom) is measured instead of LiDAR, output <folder>/camera_odometry.json.
For the visual odometry min_inliers is the smallest inlier count instead of the ICP inlier ratio.
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).parent))
import compat  # noqa: E402

k = Path(sys.argv[1])
CAMERA = len(sys.argv) > 2 and sys.argv[2] == 'camera'
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(k / 'bag'), storage_id=''), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
ODOM, INFO, OUT = (compat.topic(types, '/camera_odom'), compat.topic(types, '/camera_odom_info_lite'),
                   'camera_odometry.json') if CAMERA else ('/lidar_odom', '/lidar_odom_info_lite', 'odometry.json')
TRUTH = compat.topic(types, '/ground_truth')
odom, truth, info, delay = [], [], [], []
while r.has_next():
    name, data, tb = r.read_next()
    if name not in (ODOM, INFO, TRUTH):
        continue
    m = deserialize_message(data, get_message(types[name]))
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if name == INFO:
        if CAMERA:
            info.append((t, bool(m.lost), float(m.inliers), float(m.matches), float(m.time_estimation)))
        else:
            info.append((t, bool(m.lost), float(m.icp_inliers_ratio), float(m.icp_structural_complexity),
                         float(m.time_estimation)))
        continue
    p, q = m.pose.pose.position, m.pose.pose.orientation
    s = (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, m.pose.covariance[0])
    if name == ODOM:
        odom.append(s)
        delay.append(tb * 1e-9 - t)
    else:
        truth.append(s)
odom, truth, info = np.array(odom), np.array(truth), np.array(info, dtype=float)


def R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


good = (odom[:, 8] < 9998) & (odom[:, 0] >= truth[0, 0]) & (odom[:, 0] <= truth[-1, 0])
lost = int((odom[:, 8] >= 9998).sum())
od = odom[good]
if len(od) == 0:
    # The odometry never gave a valid position during the flight (e.g. no structure in the scan in an open field)
    s = dict(odom_messages=len(odom), lost_messages=lost, valid_messages=0,
             max_complexity=float(info[:, 3].max()) if len(info) and not CAMERA else None)
    print(json.dumps(s))
    json.dump(dict(summary=s, info=info.round(5).tolist()), open(k / OUT, 'w'))
    sys.exit(0)
G = np.column_stack([np.interp(od[:, 0], truth[:, 0], truth[:, i]) for i in (1, 2, 3)])
# The odometry counts from its own start, it is aligned with the ground truth position and attitude at the first
# common moment
i0 = np.searchsorted(truth[:, 0], od[0, 0])
H = R(truth[min(i0, len(truth) - 1), 4:8]) @ R(od[0, 4:8]).T
E = (od[:, 1:4] - od[0, 1:4]) @ H.T + G[0]
h = np.linalg.norm((E - G)[:, :2], axis=1)
v = np.abs((E - G)[:, 2])
path = float(np.linalg.norm(np.diff(G[:, :2], axis=0), axis=1).sum())
gaps = np.diff(odom[:, 0])
s = dict(duration_s=round(float(od[-1, 0] - od[0, 0]), 1), path_m=round(path, 1),
         odom_hz=round(float(1 / np.mean(gaps)), 2), longest_gap_s=round(float(gaps.max()), 2), lost_messages=lost,
         median_delay_s=round(float(np.median(delay)), 3), max_delay_s=round(float(np.max(delay)), 3),
         median_icp_time_ms=round(1000 * float(np.median(info[:, 4])), 1) if len(info) else None,
         error_percent=round(100 * float(h.max()) / path, 2), horizontal_rmse_m=round(float(np.sqrt((h ** 2).mean())), 3),
         max_horizontal_m=round(float(h.max()), 3), final_horizontal_m=round(float(h[-1]), 3),
         max_vertical_m=round(float(v.max()), 3), mean_covariance=float(od[:, 8].mean()),
         min_inliers=round(float(info[:, 2].min()), 3) if len(info) else None)
print(json.dumps(s))
json.dump(dict(summary=s, t=od[:, 0].round(3).tolist(), odom=E.round(3).tolist(), truth=G.round(3).tolist(),
               covariance=od[:, 8].tolist(), info=info.round(5).tolist()), open(k / OUT, 'w'))
