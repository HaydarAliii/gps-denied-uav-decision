# gps-denied-uav-decision

GPS olmayan ortamlarda çok rotorlu İHA'lar (UAV) için karar verme yöntemlerini araştıran bir lisans projesinin deposu. Proje, GNSS sinyali görev sırasında kesildiğinde aracın LiDAR odometrisiyle göreve devam etmesi ya da kontrollü inmesi kararını simülasyonda inceliyor. Karar katmanının kodu proje ilerledikçe bu depoya eklenecek.

Kullanılan yazılımlar: ROS 2 Jazzy, Gazebo Harmonic, PX4 SITL, RTAB-Map.

## Ön çalışma: MRS UAV System'de GNSS kesintisi

Klasör: [`on_calisma/mrs_gnss_kesintisi`](on_calisma/mrs_gnss_kesintisi)

[MRS UAV System](https://github.com/ctu-mrs/mrs_uav_system) ROS 2 sürümü, Gazebo ve PX4 SITL ile ayrı bir WSL2 dağıtımında (Ubuntu 24.04) çalıştırıldı. Araç havada asılı dururken GNSS, PX4'ün `SIM_GPS_USED` parametresi 0 yapılarak kesildi.

MRS kaybı fark etmedi. MRS'te tahmincinin sağlık kontrolü, konum mesajının belirlenen süre içinde gelip gelmediğine ve mesaj gecikmesine bakıyor. GNSS'siz kalan PX4 tahmini zamanında gelmeye devam ettiği için kayıp bu kontrolde görünmedi. PX4'ün konum tahmini kaydı ve araç kesintiden 8.46 s sonra düştü. Bu sonuç tek bir denemeye dayanıyor.

![GNSS kesintisinden sonra yükseklik ve yatay konum hatası](on_calisma/mrs_gnss_kesintisi/sekiller/mrs_px4_gps_kesintisi.png)

Üstteki grafik aracın yüksekliğini, alttaki grafik Gazebo'daki gerçek konuma göre yatay konum hatasını gösteriyor. Siyah çizgi kesinti anı, kırmızı çizgi aracın düşmeye başladığı an.

| Klasör | İçerik |
|---|---|
| `betikler/` | `kurulum.sh` WSL dağıtımına ROS 2 Jazzy ve MRS'i kurar. `mrs_baslat.sh`, `mrs_bekle.sh`, `mrs_kontrol.sh` ve `mrs_durdur.sh` MRS oturumunu başlatır, hazır olmasını bekler, durumunu yazdırır ve kapatır. `gps_kes_dene.sh` GNSS'i keser ve MRS'in tepkisini izler. `mrs_senaryo.sh` ve `senaryo_B_ayar.sh` rota üzerinde kesinti senaryolarını çalıştırır. `bag_ozet.py` ROS 2 kayıtlarından olayları çıkarır |
| `analiz/` | `ulog_analiz.py` PX4 uçuş kaydından kesinti ölçütlerini hesaplar ve grafiği çizer: `python ulog_analiz.py kayit.ulg grafik.png` |
| `kayitlar/` | Denemenin PX4 uçuş kaydı (`.ulg`) ve MRS, Gazebo ve PX4 bileşenlerinin günlükleri |
| `sekiller/` | Yukarıdaki grafik |

Kaynak kodda ilgili kontrolün yeri: [`mrs_uav_state_estimators`, commit 1ccd728](https://github.com/ctu-mrs/mrs_uav_state_estimators/tree/1ccd7283f964f78c558d09b78d3a4cc6c5e3bc42), `include/mrs_uav_state_estimators/estimators/correction.h` (`Correction::isMsgComing`) ve `config/public/gps_garmin/lat_gps.yaml`.
