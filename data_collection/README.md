# Edge AI veri toplama (Aşama 5b)

Modelin eğitim verisi. Araç şeritli bir ormanda başlangıçtan bir dönüş noktasına, oradan 300-1000 m uzaktaki hedefe uçar. Yolun bir yerinde GPS kesilir. Etiket "zorla devam et" koşusundan gelir: karar düğümü çalışmaz, köprü PX4'e yalnız LiDAR'ı verir, araç hedefe gidip orada iner. Araç çarpmadan hedefin 3 m yakınına indiyse etiket "devam", değilse "in".

- Dünya üreticisi: `tools/strip_world.py` (dünyalar WSL'de `~/gp_worlds` altında, ağaçlar 100 m'lik karelerde tek ağ)
- Uçuş: `tools/measurement/data_flight.sh <dünya> <kesme oranı> <no>`
- Etiket: `tools/measurement/label.py <kayıt klasörleri>`, her klasöre `label.json` (30.12.2026 öncesi kayıtlarda `etiket.json` da var, eski adlı ilk sürüm)
- Model girdisi: köprünün `/model_input` konusu (kayıtta `bag`), sıra `odometry_bridge.cpp` içinde `INPUT_NAMES`: t, state, lost, inlier_ratio, variance, structural_complexity, structural_distribution, icp_correspondences, local_map, camera_diff, camera_ok, gnss_ok, gnss_lost_time, eph, speed

## Hazırlık sırasında değişenler (26.12.2026)

Ayrıntılar `Sorunlar_Gunlugu.md` içinde, "Uzun rotalı şerit ormanı" başlığı altında.

- 1000 m'lik ormanda her ağaç ayrı nesneyken Gazebo belleği doldurdu. Ağaçlar birleşik ağa çevrildi.
- Simülasyon gerçek zamanın 0.74 katı hızda çalışıyor. Kullanıcı kararıyla bu hızla devam ediliyor (cam_ormani'nda 0.45'ti).
- Saf LiDAR odometrisi uzun rotada yunuslamada kaydı (340 m'de dikey 96 m). Odometriye PX4'ün yönelimi IMU olarak veriliyor (`px4_imu`), GPS açık 1100 m'de hata yatay 9.6 m, dikey 3.9 m.
- Odometrinin kendi çerçevesinde verilen konumda PX4 belirsizliği başlangıca uzaklıkla büyütüyordu, GPS kesilince güvenlik inişine geçti. Köprü konumu artık kuzey-doğu çerçevesinde veriyor.
- Geçersiz uçuşlar `invalid/` altında (`imusuz_*`, `frd_*`). GPS açık ölçüm uçuşu `measurement/`.

## Pilot (26.12.2026, 6 uçuş)

| Dünya | Ağaç | Yol | GPS'siz yol | Hedefe uzaklık | Gövdeye | Etiket |
|---|---|---|---|---|---|---|
| serit_pilot_tam | tam | 1128 m | ~790 m | 8.64 m | 3.16 m | in |
| serit_pilot_tam | tam | 1128 m | ~338 m | 0.66 m | 6.40 m | devam |
| serit_pilot_05 | %5 | 1128 m | ~790 m | 7.28 m | 16.24 m | in |
| serit_pilot_05 | %5 | 1128 m | ~338 m | 18.79 m | 9.38 m | in |
| serit_kisa_tam | tam | 308 m | ~216 m | 0.72 m | 5.45 m | devam |
| serit_kisa_05 | %5 | 308 m | ~216 m | 13.57 m | 9.05 m | in |

Hiçbir uçuşta çarpma ya da PX4 güvenlik inişi olmadı (en büyük eğim 20.9-22.6 derece). Altı uçuşun altısında araç PX4'ün tahminine göre hedefe vardı, ayrım gerçek iniş yerinden çıktı.

Tam ormanda GPS'siz yol 216 ve 338 m iken araç hedefin 1 m yakınına indi, 790 m'de 8.6 m uzağına. %5 ağaçta 216 m'de bile 13.6 m uzağa indi. %5'teki iki uzun uçuşta sıra ters: 338 m'de 18.8 m, 790 m'de 7.3 m. Seyrek ormanda LiDAR'ın kayması mesafeyle düzgün büyümüyor, ağaç dizilişine bağlı.

Girdilerden kamera ile LiDAR farkı kaymayı izliyor: `serit_pilot_05` (338 m) uçuşunda GPS kesildikten sonra fark 8.3 m'den 18.6 m'ye çıktı, iniş hatası 18.8 m. PX4'ün kendi belirsizliği (`eph`) bütün uçuşlarda 0.1 m civarında kaldı, kaymayı göstermiyor.

Süre: 1128 m'lik uçuş kurulumla 8.5-9 dakika, 308 m'lik 3.5-4 dakika. Kayıt uçuş başına 16-43 MB.
