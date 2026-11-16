#!/usr/bin/env python3
"""MRS senaryo kaydından (ros2 bag) olayları ve MRS'in konum tahminini çıkarır.

Kullanım (Ubuntu-MRS içinde): python3 bag_ozet.py <kayit klasörü>
Çıktılar kayıt klasörüne yazılır:
  olaylar.csv  : zaman, olay, değer  (GPS kesintisi, tahminci ve kontrolcü değişimleri)
  mrs_odom.csv : zaman, x, y, z      (MRS'in /uav1/estimation_manager/odom_main tahmini)
Zamanlar simülasyon saati (bag --use-sim-time ile kaydedildi), saniye.
"""
import csv
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def oku(bag_yolu):
    okuyucu = rosbag2_py.SequentialReader()
    okuyucu.open(rosbag2_py.StorageOptions(uri=str(bag_yolu)), rosbag2_py.ConverterOptions("", ""))
    turler = {t.name: get_message(t.type) for t in okuyucu.get_all_topics_and_types()}
    while okuyucu.has_next():
        konu, veri, zaman = okuyucu.read_next()
        yield konu, deserialize_message(veri, turler[konu]), zaman / 1e9


def main():
    kayit = Path(sys.argv[1])
    olaylar = []
    odom = []
    onceki = {}

    def degisti(anahtar, deger, t):
        if onceki.get(anahtar) != deger:
            onceki[anahtar] = deger
            olaylar.append((t, anahtar, deger))

    for konu, msg, t in oku(kayit / "bag"):
        if konu == "/uav1/hw_api/gnss":
            degisti("gnss_durumu", "fix_yok" if msg.status.status < 0 else "fix_var", t)
        elif konu == "/uav1/estimation_manager/diagnostics":
            degisti("tahminci", msg.current_state_estimator, t)
            degisti("tahmin_durumu", msg.sm_state, t)
        elif konu == "/uav1/control_manager/diagnostics":
            degisti("kontrolcu", msg.active_controller, t)
            degisti("izleyici", msg.active_tracker, t)
            degisti("cikis_acik", str(msg.output_enabled), t)
        elif konu == "/uav1/estimation_manager/odom_main":
            p = msg.pose.pose.position
            odom.append((t, p.x, p.y, p.z))

    with open(kayit / "olaylar.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["zaman", "olay", "deger"])
        w.writerows((f"{t:.3f}", o, d) for t, o, d in olaylar)
    with open(kayit / "mrs_odom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["zaman", "x", "y", "z"])
        w.writerows((f"{t:.3f}", f"{x:.3f}", f"{y:.3f}", f"{z:.3f}") for t, x, y, z in odom)

    t0 = next((t for t, o, d in olaylar if o == "gnss_durumu" and d == "fix_yok"), None)
    for t, o, d in olaylar:
        goreli = f"{t - t0:+8.2f} s" if t0 is not None else f"{t:10.2f}"
        print(f"{goreli}  {o:14s} {d}")


if __name__ == "__main__":
    main()
