#!/usr/bin/env python3
"""Extracts the events and the MRS position estimate from an MRS scenario recording (ros2 bag).

Usage (inside Ubuntu-MRS): python3 bag_summary.py <recording folder>
Outputs are written into the recording folder:
  events.csv   : time, event, value  (GNSS loss, estimator and controller changes)
  mrs_odom.csv : time, x, y, z       (MRS estimate /uav1/estimation_manager/odom_main)
Times are the simulation clock (the bag was recorded with --use-sim-time), seconds.
"""
import csv
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_path)), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        yield topic, deserialize_message(data, types[topic]), stamp / 1e9


def main():
    folder = Path(sys.argv[1])
    events = []
    odom = []
    last = {}

    def changed(key, value, t):
        if last.get(key) != value:
            last[key] = value
            events.append((t, key, value))

    for topic, msg, t in read(folder / "bag"):
        if topic == "/uav1/hw_api/gnss":
            changed("gnss_state", "no_fix" if msg.status.status < 0 else "fix", t)
        elif topic == "/uav1/estimation_manager/diagnostics":
            changed("estimator", msg.current_state_estimator, t)
            changed("estimation_state", msg.sm_state, t)
        elif topic == "/uav1/control_manager/diagnostics":
            changed("controller", msg.active_controller, t)
            changed("tracker", msg.active_tracker, t)
            changed("output_enabled", str(msg.output_enabled), t)
        elif topic == "/uav1/estimation_manager/odom_main":
            p = msg.pose.pose.position
            odom.append((t, p.x, p.y, p.z))

    with open(folder / "events.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "event", "value"])
        w.writerows((f"{t:.3f}", e, v) for t, e, v in events)
    with open(folder / "mrs_odom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "x", "y", "z"])
        w.writerows((f"{t:.3f}", f"{x:.3f}", f"{y:.3f}", f"{z:.3f}") for t, x, y, z in odom)

    t0 = next((t for t, e, v in events if e == "gnss_state" and v == "no_fix"), None)
    for t, e, v in events:
        relative = f"{t - t0:+8.2f} s" if t0 is not None else f"{t:10.2f}"
        print(f"{relative}  {e:16s} {v}")


if __name__ == "__main__":
    main()
