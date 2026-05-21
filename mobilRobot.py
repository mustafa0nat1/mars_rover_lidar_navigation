import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

# Sonuçların her çalıştırıldığında aynı çıkması için rastgelelik tohumu (seed)
np.random.seed(42)


# ==========================================
# 1. ORTAM VE ENGELLER (Mars Yüzeyi)
# ==========================================
class MarsOrtami:
    def __init__(self):
        # 30x30 metrelik simülasyon alanı
        self.x_min, self.x_max = 0.0, 30.0
        self.y_min, self.y_max = 0.0, 30.0

        # Başlangıç ve hedef noktaları
        self.baslangic = np.array([2.0, 2.0])
        self.hedef = np.array([27.0, 27.0])

        # Engeller: (x, y, yarıçap) formatında
        self.engeller = np.array([
            [8.0, 6.0, 1.8], [6.0, 12.0, 2.0], [12.0, 10.0, 1.5],
            [15.0, 6.0, 1.6], [11.0, 17.0, 2.2], [17.0, 14.0, 1.7],
            [20.0, 9.0, 1.5], [22.0, 18.0, 2.0], [16.0, 22.0, 1.8],
            [24.0, 23.0, 1.6], [9.0, 23.0, 1.9], [25.0, 13.0, 1.4],
            [13.0, 26.0, 1.5],
        ])


# ==========================================
# 2. ROBOT KİNEMATİĞİ (Diferansiyel Sürüş)
# ==========================================
class Robot:
    def __init__(self, ilk_konum):
        self.gercek_durum = np.array(ilk_konum, dtype=float)  # [x, y, theta]
        self.max_hiz = 1.2
        self.max_aci_hiz = 1.5

    def hareket_modeli(self, durum, kontrol, dt):
        """Basit kinematik hareket modeli ile bir sonraki konumu hesaplar."""
        x, y, theta = durum
        v, omega = kontrol

        yeni_x = x + v * np.cos(theta) * dt
        yeni_y = y + v * np.sin(theta) * dt
        yeni_theta = theta + omega * dt

        # Açıyı -pi ile +pi arasında tut
        yeni_theta = np.arctan2(np.sin(yeni_theta), np.cos(yeni_theta))
        return np.array([yeni_x, yeni_y, yeni_theta])

    def adim_at(self, kontrol, dt):
        """Gerçek robotu belirlenen süre (dt) kadar ilerletir."""
        v = np.clip(kontrol[0], -self.max_hiz, self.max_hiz)
        omega = np.clip(kontrol[1], -self.max_aci_hiz, self.max_aci_hiz)
        self.gercek_durum = self.hareket_modeli(self.gercek_durum, [v, omega], dt)
        return np.array([v, omega])


# ==========================================
# 3. SENSÖR SİMÜLASYONLARI
# ==========================================
class LidarSensoru:
    """Etraftaki engelleri algılamak için 360 derece lazer taraması yapar."""

    def __init__(self, isin_sayisi=72, max_mesafe=8.0, gurultu=0.05):
        self.isin_sayisi = isin_sayisi
        self.max_mesafe = max_mesafe
        self.gurultu = gurultu
        self.acilar = np.linspace(-np.pi, np.pi, isin_sayisi, endpoint=False)

    def tara(self, robot_durumu, ortam):
        """Işın göndererek engellere olan mesafeleri ölçer."""
        x, y, theta = robot_durumu
        mesafeler = np.full(self.isin_sayisi, self.max_mesafe)

        for i, a in enumerate(self.acilar):
            isin_acisi = theta + a
            for d in np.arange(0.1, self.max_mesafe, 0.1):
                px = x + d * np.cos(isin_acisi)
                py = y + d * np.sin(isin_acisi)

                if px < ortam.x_min or px > ortam.x_max or py < ortam.y_min or py > ortam.y_max:
                    mesafeler[i] = d;
                    break

                carpti = False
                for engel in ortam.engeller:
                    if np.hypot(px - engel[0], py - engel[1]) <= engel[2]:
                        mesafeler[i] = d;
                        carpti = True;
                        break
                if carpti: break

        mesafeler += np.random.normal(0, self.gurultu, self.isin_sayisi)
        return np.clip(mesafeler, 0.0, self.max_mesafe)

    def noktalara_cevir(self, robot_durumu, mesafeler):
        """Ölçülen mesafeleri (x,y) koordinatlarına çevirir."""
        x, y, theta = robot_durumu
        noktalar = []
        for a, d in zip(self.acilar, mesafeler):
            if d < self.max_mesafe - 0.001:
                noktalar.append([x + d * np.cos(theta + a), y + d * np.sin(theta + a)])
        return np.array(noktalar) if noktalar else np.empty((0, 2))


class İcYapiSensorleri:
    """Tekerlek enkoderi (hız) ve IMU (açı) sensörlerini taklit eder."""

    def __init__(self):
        self.hiz_gurultu, self.olcek_hata = 0.03, 1.02
        self.aci_hiz_gurultu, self.aci_gurultu, self.kayma = 0.02, 0.03, 0.005

    def hiz_olc(self, gercek_hiz):
        return gercek_hiz * self.olcek_hata + np.random.normal(0, self.hiz_gurultu)

    def aci_hizi_olc(self, gercek_aci_hizi):
        return gercek_aci_hizi + self.kayma + np.random.normal(0, self.aci_hiz_gurultu)

    def aciyi_olc(self, gercek_aci):
        m = gercek_aci + np.random.normal(0, self.aci_gurultu)
        return np.arctan2(np.sin(m), np.cos(m))


# ==========================================
# 4. VERİ İŞLEME VE FİLTRELEME
# ==========================================
def engelleri_kumele(noktalar, mesafe_siniri=0.6):
    """LiDAR'dan gelen noktaları gruplayarak engellerin merkezini bulur."""
    if len(noktalar) == 0: return []
    kumeler, kullanilanlar = [], np.zeros(len(noktalar), dtype=bool)

    for i in range(len(noktalar)):
        if kullanilanlar[i]: continue
        kume = [noktalar[i]]
        kullanilanlar[i] = True
        degisti = True
        while degisti:
            degisti = False
            for j in range(len(noktalar)):
                if not kullanilanlar[j]:
                    for n in kume:
                        if np.hypot(noktalar[j][0] - n[0], noktalar[j][1] - n[1]) < mesafe_siniri:
                            kume.append(noktalar[j])
                            kullanilanlar[j] = True
                            degisti = True
                            break
        kumeler.append(np.mean(kume, axis=0))
    return kumeler


class EKF_Filtresi:
    """Sensör Füzyonu: Sensörlerden gelen gürültülü verileri birleştirerek en iyi tahmini yapar."""

    def __init__(self, ilk_durum):
        self.x = np.array(ilk_durum, dtype=float)
        self.P = np.diag([0.1, 0.1, 0.05])
        self.Q = np.diag([0.02, 0.02, 0.01])
        self.R = np.array([[0.03]])

    def tahmin_et(self, hiz, aci_hizi, dt):
        """Enkoder ve IMU hız verisiyle yeni konumu tahmin eder."""
        x, y, theta = self.x
        self.x = np.array([
            x + hiz * np.cos(theta) * dt,
            y + hiz * np.sin(theta) * dt,
            np.arctan2(np.sin(theta + aci_hizi * dt), np.cos(theta + aci_hizi * dt))
        ])
        F = np.array([
            [1.0, 0.0, -hiz * np.sin(theta) * dt],
            [0.0, 1.0, hiz * np.cos(theta) * dt],
            [0.0, 0.0, 1.0]
        ])
        self.P = F @ self.P @ F.T + self.Q

    def guncelle(self, olculen_aci):
        """IMU'dan gelen açı verisi ile tahmini düzeltir."""
        H = np.array([[0.0, 0.0, 1.0]])
        fark = olculen_aci - self.x[2]
        fark = np.arctan2(np.sin(fark), np.cos(fark))

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + (K @ np.array([fark])).flatten()
        self.x[2] = np.arctan2(np.sin(self.x[2]), np.cos(self.x[2]))
        self.P = (np.eye(3) - K @ H) @ self.P


# ==========================================
# 5. NAVİGASYON (Yapay Potansiyel Alan)
# ==========================================
class Navigasyon:
    """Hedefe çekim, engellere itme kuvveti uygulayarak rotayı belirler."""

    def kontrol_hesapla(self, durum, hedef, engeller, robot):
        px, py, theta = durum
        hedefe_vektor = hedef - np.array([px, py])
        hedef_mesafe = np.linalg.norm(hedefe_vektor)
        kuvvet = 1.0 * hedefe_vektor / (hedef_mesafe + 1e-6)

        for engel in engeller:
            fark = np.array([px - engel[0], py - engel[1]])
            mesafe = np.linalg.norm(fark)
            if 0.001 < mesafe < 4.0:
                buyukluk = 2.5 * (1.0 / mesafe - 1.0 / 4.0) / (mesafe ** 2)
                kuvvet += buyukluk * fark / mesafe

        istenen_aci = np.arctan2(kuvvet[1], kuvvet[0])
        aci_hatasi = np.arctan2(np.sin(istenen_aci - theta), np.cos(istenen_aci - theta))
        aci_hizi = 2.0 * aci_hatasi
        hiz = robot.max_hiz * np.cos(aci_hatasi) * min(1.0, hedef_mesafe / 2.0)

        return np.array([max(hiz, 0.0), aci_hizi]), hedef_mesafe


# ==========================================
# 6. SİMÜLASYONU ÇALIŞTIRMA VE ÇİZİM
# ==========================================
def simulasyonu_calistir():
    print("=" * 55)
    print(" MARS ROVER OTONOM NAVİGASYON SİMÜLASYONU BAŞLATILIYOR")
    print("=" * 55)

    ortam = MarsOrtami()
    baslangic = [ortam.baslangic[0], ortam.baslangic[1], np.deg2rad(45)]

    robot = Robot(baslangic)
    lidar = LidarSensoru()
    sensorler = İcYapiSensorleri()
    ekf = EKF_Filtresi(baslangic)
    navigasyon = Navigasyon()

    dt = 0.1
    kayit = {"gercek": [], "ekf": [], "kor_surus": [], "zaman": [], "lidar_ham": None, "lidar_filtreli": None,
             "ornek_robot": None}
    kor_surus = np.array(baslangic)

    ulasildi = False

    for adim in range(1500):
        gercek_durum = robot.gercek_durum.copy()

        ham_mesafe = lidar.tara(gercek_durum, ortam)
        filtrelenmis = ham_mesafe.copy()
        for i in range(len(ham_mesafe)):
            filtrelenmis[i] = np.median([ham_mesafe[(i - 1) % 72], ham_mesafe[i], ham_mesafe[(i + 1) % 72]])
        filtrelenmis[filtrelenmis > 0.98 * 8.0] = 8.0

        noktalar = lidar.noktalara_cevir(gercek_durum, filtrelenmis)
        bulunan_engeller = engelleri_kumele(noktalar)

        if adim == 60:
            kayit["lidar_ham"] = lidar.noktalara_cevir(gercek_durum, ham_mesafe)
            kayit["lidar_filtreli"] = noktalar
            kayit["ornek_robot"] = gercek_durum.copy()

        kontrol, uzaklik = navigasyon.kontrol_hesapla(ekf.x, ortam.hedef, bulunan_engeller, robot)
        uygulanan = robot.adim_at(kontrol, dt)

        olc_hiz = sensorler.hiz_olc(uygulanan[0])
        olc_aci_hizi = sensorler.aci_hizi_olc(uygulanan[1])
        olc_aci = sensorler.aciyi_olc(robot.gercek_durum[2])

        kor_surus = np.array([
            kor_surus[0] + olc_hiz * np.cos(kor_surus[2]) * dt,
            kor_surus[1] + olc_hiz * np.sin(kor_surus[2]) * dt,
            np.arctan2(np.sin(kor_surus[2] + olc_aci_hizi * dt), np.cos(kor_surus[2] + olc_aci_hizi * dt))
        ])

        ekf.tahmin_et(olc_hiz, olc_aci_hizi, dt)
        ekf.guncelle(olc_aci)

        kayit["gercek"].append(robot.gercek_durum.copy())
        kayit["ekf"].append(ekf.x.copy())
        kayit["kor_surus"].append(kor_surus.copy())
        kayit["zaman"].append(adim * dt)

        if uzaklik < 0.8:
            ulasildi = True
            print(f"[BİLGİ] Hedefe ulaşıldı! Adım: {adim}, Süre: {adim * dt:.1f} s")
            break

    if not ulasildi:
        print("[UYARI] Maksimum adım sayısına ulaşıldı, hedefe varılamadı.")

    for k in ["gercek", "ekf", "kor_surus", "zaman"]:
        kayit[k] = np.array(kayit[k])
    return ortam, kayit


def grafikleri_ciz_ve_raporla(ortam, kayit):
    gercek, ekf, kor, z = kayit["gercek"], kayit["ekf"], kayit["kor_surus"], kayit["zaman"]

    # Hata hesaplamaları
    hata_ekf = np.linalg.norm(gercek[:, :2] - ekf[:, :2], axis=1)
    hata_kor = np.linalg.norm(gercek[:, :2] - kor[:, :2], axis=1)

    rmse_ekf = np.sqrt(np.mean(hata_ekf ** 2))
    mae_ekf = np.mean(np.abs(hata_ekf))

    rmse_kor = np.sqrt(np.mean(hata_kor ** 2))
    mae_kor = np.mean(np.abs(hata_kor))

    # --- KONSOLA DETAYLI HATA RAPORU YAZDIRMA ---
    print("\n" + "=" * 55)
    print("           HATA ANALİZİ ÖZETİ")
    print("=" * 55)
    print(f"{'Yöntem':<22}{'RMSE [m]':<15}{'MAE [m]':<15}")
    print("-" * 55)
    print(f"{'Dead Reckoning':<22}{rmse_kor:<15.4f}{mae_kor:<15.4f}")
    print(f"{'EKF Sensör Füzyonu':<22}{rmse_ekf:<15.4f}{mae_ekf:<15.4f}")
    print("-" * 55)
    iyilesme = (1 - rmse_ekf / rmse_kor) * 100 if rmse_kor > 0 else 0
    print(f"EKF füzyonu, dead reckoning'e göre konum hatasını \n%{iyilesme:.1f} azalttı.")
    print("=" * 55)

    # --- 6 BÖLMELİ GRAFİK ÇİZİMİ ---
    fig = plt.figure(figsize=(18, 10))
    fig.suptitle("Mars Rover - LiDAR Tabanlı Otonom Navigasyon ve Sensör Füzyonu", fontsize=16, fontweight="bold")

    # (a) Ortam Haritası
    ax1 = fig.add_subplot(2, 3, 1)
    ax1.set_title("(a) Ortam Haritası ve Robot Yolu")
    for eng in ortam.engeller: ax1.add_patch(Circle((eng[0], eng[1]), eng[2], color="#A0522D", alpha=0.6))
    ax1.plot(*ortam.baslangic, "go", markersize=12, label="Başlangıç")
    ax1.plot(*ortam.hedef, "r*", markersize=18, label="Hedef")
    ax1.plot(gercek[:, 0], gercek[:, 1], "b-", lw=2, label="Gerçek Yol")
    ax1.plot(ekf[:, 0], ekf[:, 1], "m--", lw=1.8, label="EKF Tahmini Yol")
    ax1.set_xlabel("X [m]");
    ax1.set_ylabel("Y [m]");
    ax1.legend(loc="lower right", fontsize=8);
    ax1.grid(True, alpha=0.3)
    ax1.set_xlim(0, 30);
    ax1.set_ylim(0, 30);
    ax1.set_aspect("equal")

    # (b) Yol Karşılaştırması
    ax2 = fig.add_subplot(2, 3, 2)
    ax2.set_title("(b) Yol Karşılaştırması (Lokalizasyon)")
    for eng in ortam.engeller: ax2.add_patch(Circle((eng[0], eng[1]), eng[2], color="#A0522D", alpha=0.3))
    ax2.plot(*ortam.baslangic, "go", markersize=12)
    ax2.plot(*ortam.hedef, "r*", markersize=18)
    ax2.plot(gercek[:, 0], gercek[:, 1], "b-", lw=2.5, label="Gerçek Yol")
    ax2.plot(ekf[:, 0], ekf[:, 1], "m--", lw=1.8, label="EKF Füzyon")
    ax2.plot(kor[:, 0], kor[:, 1], "c:", lw=2, label="Dead Reckoning")
    ax2.set_xlabel("X [m]");
    ax2.set_ylabel("Y [m]");
    ax2.legend(loc="lower right", fontsize=8);
    ax2.grid(True, alpha=0.3)
    ax2.set_xlim(0, 30);
    ax2.set_ylim(0, 30);
    ax2.set_aspect("equal")

    # (c) LiDAR Tarama
    ax3 = fig.add_subplot(2, 3, 3)
    ax3.set_title("(c) LiDAR Tarama: Ham vs Filtrelenmiş")
    rob = kayit["ornek_robot"]
    for eng in ortam.engeller: ax3.add_patch(Circle((eng[0], eng[1]), eng[2], color="#A0522D", alpha=0.2))
    ax3.scatter(kayit["lidar_ham"][:, 0], kayit["lidar_ham"][:, 1], c="orange", s=15, alpha=0.6, label="Ham LiDAR")
    ax3.scatter(kayit["lidar_filtreli"][:, 0], kayit["lidar_filtreli"][:, 1], c="green", s=15, label="Filtreli LiDAR")
    ax3.plot(rob[0], rob[1], "b^", markersize=12, label="Rover")
    ax3.set_xlim(rob[0] - 8, rob[0] + 8);
    ax3.set_ylim(rob[1] - 8, rob[1] + 8)
    ax3.set_xlabel("X [m]");
    ax3.set_ylabel("Y [m]");
    ax3.legend(loc="upper right", fontsize=8);
    ax3.grid(True, alpha=0.3)
    ax3.set_aspect("equal")

    # (d) Konum Zaman Serisi
    ax4 = fig.add_subplot(2, 3, 4)
    ax4.set_title("(d) Konum Zaman Serisi: x(t), y(t)")
    ax4.plot(z, gercek[:, 0], "b-", lw=1.5, label="Gerçek x")
    ax4.plot(z, ekf[:, 0], "m--", lw=1.5, label="EKF x")
    ax4.plot(z, gercek[:, 1], "g-", lw=1.5, label="Gerçek y")
    ax4.plot(z, ekf[:, 1], "r--", lw=1.5, label="EKF y")
    ax4.set_xlabel("Zaman [s]");
    ax4.set_ylabel("Konum [m]");
    ax4.legend(loc="upper left", fontsize=8);
    ax4.grid(True, alpha=0.3)

    # (e) Konum Hatası
    ax5 = fig.add_subplot(2, 3, 5)
    ax5.set_title("(e) Konum Hatası (Zaman Boyunca)")
    ax5.plot(z, hata_kor, "c-", lw=1.8, label=f"Dead Reckoning (RMSE={rmse_kor:.3f} m)")
    ax5.plot(z, hata_ekf, "m-", lw=1.8, label=f"EKF Füzyon (RMSE={rmse_ekf:.3f} m)")
    ax5.set_xlabel("Zaman [s]");
    ax5.set_ylabel("Konum Hatası [m]");
    ax5.legend(loc="upper left", fontsize=8);
    ax5.grid(True, alpha=0.3)

    # (f) Yönelim
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.set_title("(f) Yönelim θ(t)")
    ax6.plot(z, np.rad2deg(gercek[:, 2]), "b-", lw=1.5, label="Gerçek θ")
    ax6.plot(z, np.rad2deg(ekf[:, 2]), "m--", lw=1.5, label="EKF θ")
    ax6.set_xlabel("Zaman [s]");
    ax6.set_ylabel("Yönelim [derece]");
    ax6.legend(loc="upper right", fontsize=8);
    ax6.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    cikis_adi = "mars_rover_sonuclar.png"
    plt.savefig(cikis_adi, dpi=150)
    print(f"\n[BİLGİ] Grafikler kaydedildi: {cikis_adi}")
    plt.show()


if __name__ == "__main__":
    ortam, kayit = simulasyonu_calistir()
    grafikleri_ciz_ve_raporla(ortam, kayit)
    print("\n[BİLGİ] Simülasyon tamamlandı.\n")