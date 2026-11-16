"""PX4 uçuş kaydından GPS kesintisi ölçütlerini çıkarır.

Kullanım: python ulog_analiz.py kayit.ulg [grafik.png]

Zaman sıfırı GPS'in kesildiği an (sensor_gps.fix_type ilk kez 3'ün altına düştüğü an).
"""
import sys

import numpy as np
from pyulog import ULog


def konu(u, ad):
    return u.get_dataset(ad).data


def ilk(t, kosul):
    i = np.flatnonzero(kosul)
    return t[i[0]] if len(i) else None


def main():
    yol = sys.argv[1]
    u = ULog(yol)

    gps = konu(u, "sensor_gps")
    t_gps = gps["timestamp"] / 1e6
    t0 = ilk(t_gps, gps["fix_type"] < 3)
    if t0 is None:
        print("GPS kesintisi bulunamadı")
        return

    lp = konu(u, "vehicle_local_position")
    gt = konu(u, "vehicle_local_position_groundtruth")
    t_lp = lp["timestamp"] / 1e6
    t_gt = gt["timestamp"] / 1e6

    # tahmini gerçek konumun zamanlarına göre eşle
    est = np.column_stack([np.interp(t_gt, t_lp, lp[k]) for k in ("x", "y", "z")])
    ger = np.column_stack([gt[k] for k in ("x", "y", "z")])

    # iki çerçevenin başlangıç farkını GPS kesilmeden önceki 5 s'nin ortalamasıyla gider
    once = (t_gt > t0 - 5) & (t_gt < t0)
    ofset = (est[once] - ger[once]).mean(axis=0)
    hata = np.linalg.norm((est - ofset - ger)[:, :2], axis=1)

    flags = konu(u, "estimator_status_flags")
    t_fl = flags["timestamp"] / 1e6
    t_ekf = ilk(t_fl, (t_fl > t0) & (flags["cs_gnss_pos"] == 0))

    arm = konu(u, "actuator_armed")
    t_arm = arm["timestamp"] / 1e6
    t_disarm = ilk(t_arm, (t_arm > t0) & (arm["armed"] == 0))

    land = konu(u, "vehicle_land_detected")
    t_land = ilk(land["timestamp"] / 1e6, (land["timestamp"] / 1e6 > t0) & (land["landed"] == 1))

    kesinti_nokta = ger[np.searchsorted(t_gt, t0)]
    son = ger[-1]

    print(f"kayit: {yol}")
    print(f"GPS kesintisi: kayit icinde {t0 - t_gps[0]:.2f} s")
    if t_ekf is not None:
        print(f"EKF2 GNSS konum fuzyonunu birakti: +{t_ekf - t0:.2f} s")
    if t_disarm is not None:
        print(f"motorlar kapandi: +{t_disarm - t0:.2f} s")
    if t_land is not None:
        print(f"yere degdi (land detector): +{t_land - t0:.2f} s")
    sonra = t_gt > t0
    if t_disarm is not None:
        sonra &= t_gt < t_disarm
    if sonra.any():
        print(f"yatay hata (kesinti sonrasi, motorlar kapanana kadar): ortalama {hata[sonra].mean():.2f} m, "
              f"RMSE {np.sqrt((hata[sonra] ** 2).mean()):.2f} m, en buyuk {hata[sonra].max():.2f} m")
    print(f"gercek konum kesinti aninda: ({kesinti_nokta[0]:.2f}, {kesinti_nokta[1]:.2f}, {-kesinti_nokta[2]:.2f}) m")
    print(f"gercek konum kayit sonunda: ({son[0]:.2f}, {son[1]:.2f}, {-son[2]:.2f}) m")
    print(f"kesinti noktasina yatay uzaklik: {np.linalg.norm((son - kesinti_nokta)[:2]):.2f} m")

    if len(sys.argv) > 2:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        pencere = (t_gt > t0 - 10) & (t_gt < (t_disarm or t_gt[-1]) + 5)
        t = t_gt[pencere] - t0
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
        a1.plot(t, -ger[pencere, 2], label="gerçek (Gazebo)")
        a1.plot(t, -(est - ofset)[pencere, 2], "--", label="PX4 EKF2 tahmini")
        a1.set_ylabel("yükseklik [m]")
        a1.legend()
        a2.plot(t, hata[pencere])
        a2.set_ylabel("yatay konum hatası [m]")
        a2.set_xlabel("GPS kesintisinden sonra geçen süre [s]")
        for a in (a1, a2):
            a.axvline(0, color="k", lw=0.8)
            if t_disarm is not None:
                a.axvline(t_disarm - t0, color="r", lw=0.8)
        fig.tight_layout()
        fig.savefig(sys.argv[2], dpi=150)


if __name__ == "__main__":
    main()
