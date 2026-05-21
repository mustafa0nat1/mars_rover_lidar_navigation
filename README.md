# Mars Rover — LiDAR Tabanlı Otonom Navigasyon

Mobil Robotlar dersi proje ödevi. Mars yüzeyinde hareket eden bir rover'ın, LiDAR, IMU ve tekerlek enkoderi kullanarak başlangıç noktasından hedefe güvenli şekilde ulaşmasını 2B olarak simüle eder.

**Öğrenci:** Mustafa Onat | **No:** 22406601035

---

## Senaryo

Rover, 30×30 m'lik bir Mars yüzeyinde 13 engel (krater/kaya) arasından geçerek (2, 2)'deki iniş noktasından (27, 27)'deki kaya örneğine ulaşmaya çalışmaktadır. Tüm sensör ölçümlerine Gauss gürültüsü eklenmiştir.

---

## Ne yapıyor?

- **LiDAR işleme:** 72 ışınlı 360° tarama, medyan filtre, engel kümeleme
- **Sensör füzyonu:** Enkoder + IMU + LiDAR verisi Extended Kalman Filtresi (EKF) ile birleştiriliyor [4]
- **Lokalizasyon:** EKF tahmini ile dead reckoning karşılaştırılıyor (RMSE ve MAE)
- **Navigasyon:** Non-holonomic diferansiyel sürüş [6] + Yapay Potansiyel Alan (APF) [5] ile reaktif engel kaçınma
- **Çıktı:** 6 panelli grafik — yol, LiDAR taraması, hata analizi, yönelim

---

## Kurulum

Sadece numpy ve matplotlib gerekli:

```bash
pip install numpy matplotlib
```

---

## Çalıştırma

```bash
python mobilRobot.py
```

Çalışınca konsolda hedefe ulaşma süresi ve RMSE/MAE değerleri yazdırılır, `mars_rover_sonuclar.png` dosyası oluşturulur.

Grafiği ekranda görmek için `mobilRobot.py`'nin son satırındaki `#plt.show()` yorumunu kaldırın.

---

## Kod yapısı

Tüm kod tek dosyada (`mobilRobot.py`):

| Sınıf / Fonksiyon | Ne işe yarıyor |
|---|---|
| `MarsOrtami` | Ortam sınırları, engeller, başlangıç/hedef |
| `Robot` | Non-holonomic hareket modeli |
| `LidarSensoru` | Ray casting tabanlı LiDAR taraması |
| `İcYapiSensorleri` | Enkoder ve IMU simülasyonu (gürültülü) |
| `engelleri_kumele()` | LiDAR noktalarını kümeleyerek engel merkezi bulma |
| `EKF_Filtresi` | Extended Kalman Filtresi (predict + update) |
| `Navigasyon` | APF tabanlı kontrol hesaplama |
| `simulasyonu_calistir()` | Ana döngü |
| `grafikleri_ciz_ve_raporla()` | Görselleştirme + hata analizi |

---

## Sonuçlar

| Yöntem | RMSE [m] | MAE [m] |
|---|---|---|
| Dead Reckoning | 1.4412 | 1.0648 |
| EKF Sensör Füzyonu | 0.3931 | 0.3403 |

EKF, dead reckoning'e kıyasla konum hatasını yaklaşık **%72.7 azaltmıştır**.

---

## Yapay Zeka Kullanım Beyanı

Kullanılan araç: **Claude Opus 4.7 (Anthropic)**

Yapay zekanın kullandığı bölümler:
- EKF_Filtresi sınıfının ilk taslağı
- Hata ayıklama desteği
- Rapor ve README dil düzenlemesi

Öğrencinin kendi katkıları:
- Mars senaryosunun ve engel yerleşiminin tasarlanması
- Kodun test edilmesi, parametrelerin ayarlanması
- Grafiklerin yorumlanması ve hata analizinin yapılması

---

## Kaynaklar

[1] V. Ušinskis vd., "Sensor-fusion based navigation for autonomous mobile robot," *Sensors*, 25(4), 2025, doi: 10.3390/s25041248.

[2] Y. Ou vd., "Autonomous navigation by mobile robot with sensor fusion based on deep reinforcement learning," *Sensors*, 24(12), 2024, doi: 10.3390/s24123895.

[3] B. Zhang ve C. Li, "The optimization and application research of the RRT-APF-based path planning algorithm," *Electronics*, 13(24), 2024, doi: 10.3390/electronics13244963.

[4] S. Thrun, W. Burgard ve D. Fox, *Probabilistic Robotics*. MIT Press, 2005.

[5] O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots," *Int. Journal of Robotics Research*, 5(1), ss. 90–98, 1986, doi: 10.1177/027836498600500106.

[6] R. Siegwart, I. R. Nourbakhsh ve D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2. baskı. MIT Press, 2011.
