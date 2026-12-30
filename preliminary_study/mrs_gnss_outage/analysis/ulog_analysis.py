"""Extracts the GNSS outage metrics from a PX4 flight log.

Usage: python ulog_analysis.py log.ulg [figure.png]

Time zero is the GNSS loss (the first moment sensor_gps.fix_type drops below 3).
"""
import sys

import numpy as np
from pyulog import ULog


def topic(u, name):
    return u.get_dataset(name).data


def first(t, condition):
    i = np.flatnonzero(condition)
    return t[i[0]] if len(i) else None


def main():
    path = sys.argv[1]
    u = ULog(path)

    gps = topic(u, "sensor_gps")
    t_gps = gps["timestamp"] / 1e6
    t0 = first(t_gps, gps["fix_type"] < 3)
    if t0 is None:
        print("no GNSS outage found")
        return

    lp = topic(u, "vehicle_local_position")
    gt = topic(u, "vehicle_local_position_groundtruth")
    t_lp = lp["timestamp"] / 1e6
    t_gt = gt["timestamp"] / 1e6

    # the estimate is matched to the ground truth timestamps
    est = np.column_stack([np.interp(t_gt, t_lp, lp[k]) for k in ("x", "y", "z")])
    truth = np.column_stack([gt[k] for k in ("x", "y", "z")])

    # the initial offset between the two frames is removed with the mean of the 5 s before the GNSS loss
    before = (t_gt > t0 - 5) & (t_gt < t0)
    offset = (est[before] - truth[before]).mean(axis=0)
    error = np.linalg.norm((est - offset - truth)[:, :2], axis=1)

    flags = topic(u, "estimator_status_flags")
    t_fl = flags["timestamp"] / 1e6
    t_ekf = first(t_fl, (t_fl > t0) & (flags["cs_gnss_pos"] == 0))

    arm = topic(u, "actuator_armed")
    t_arm = arm["timestamp"] / 1e6
    t_disarm = first(t_arm, (t_arm > t0) & (arm["armed"] == 0))

    land = topic(u, "vehicle_land_detected")
    t_land = first(land["timestamp"] / 1e6, (land["timestamp"] / 1e6 > t0) & (land["landed"] == 1))

    cut_point = truth[np.searchsorted(t_gt, t0)]
    last = truth[-1]

    print(f"log: {path}")
    print(f"GNSS outage: {t0 - t_gps[0]:.2f} s into the log")
    if t_ekf is not None:
        print(f"EKF2 stopped fusing GNSS position: +{t_ekf - t0:.2f} s")
    if t_disarm is not None:
        print(f"motors disarmed: +{t_disarm - t0:.2f} s")
    if t_land is not None:
        print(f"touchdown (land detector): +{t_land - t0:.2f} s")
    after = t_gt > t0
    if t_disarm is not None:
        after &= t_gt < t_disarm
    if after.any():
        print(f"horizontal error (after the outage, until disarm): mean {error[after].mean():.2f} m, "
              f"RMSE {np.sqrt((error[after] ** 2).mean()):.2f} m, max {error[after].max():.2f} m")
    print(f"true position at the outage: ({cut_point[0]:.2f}, {cut_point[1]:.2f}, {-cut_point[2]:.2f}) m")
    print(f"true position at the end of the log: ({last[0]:.2f}, {last[1]:.2f}, {-last[2]:.2f}) m")
    print(f"horizontal distance to the outage point: {np.linalg.norm((last - cut_point)[:2]):.2f} m")

    if len(sys.argv) > 2:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        window = (t_gt > t0 - 10) & (t_gt < (t_disarm or t_gt[-1]) + 5)
        t = t_gt[window] - t0
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
        a1.plot(t, -truth[window, 2], label="ground truth (Gazebo)")
        a1.plot(t, -(est - offset)[window, 2], "--", label="PX4 EKF2 estimate")
        a1.set_ylabel("height [m]")
        a1.legend()
        a2.plot(t, error[window])
        a2.set_ylabel("horizontal position error [m]")
        a2.set_xlabel("time since the GNSS outage [s]")
        for a in (a1, a2):
            a.axvline(0, color="k", lw=0.8)
            if t_disarm is not None:
                a.axvline(t_disarm - t0, color="r", lw=0.8)
        fig.tight_layout()
        fig.savefig(sys.argv[2], dpi=150)


if __name__ == "__main__":
    main()
