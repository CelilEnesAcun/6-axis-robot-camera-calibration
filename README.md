# 🤖 CalibreV2.1 — Otonom Robot Kalibrasyon Sistemi

> Intel RealSense derinlik kamerası ve AprilTag fiducial marker'larını kullanarak Fairino endüstriyel kolunun masa/yüzey üzerindeki konumunu **otomatik olarak** kalibre eden bir masaüstü uygulaması.

---

## İçindekiler

- [Sistem Mimarisi](#-sistem-mimarisi)
- [Dosya Yapısı](#-dosya-yapısı)
- [Modüller](#-modüller)
- [Kurulum & Gereksinimler](#️-kurulum--gereksinimler)
- [Çalıştırma](#-çalıştırma)
- [Konfigürasyon](#️-konfigürasyon-configjson)
- [Kullanım Akışı](#-kullanım-akışı)
- [Çıktı Dosyaları](#-çıktı-dosyaları)

---

##  Sistem Mimarisi

```
┌─────────────────────────────────────────────────────────────┐
│                         main.py                             │
│                   (PyQt5 uygulamasını başlatır)             │
└────────────────────────┬────────────────────────────────────┘
                         │
              ┌──────────▼──────────┐
              │      arayuz.py      │
              │  (PyQt5 GUI Katmanı)│
              └──────────┬──────────┘
                         │  sinyaller (pyqtSignal)
              ┌──────────▼──────────┐
              │      sistem.py      │  ← QThread (arka plan işçisi)
              │   (SistemWorker)    │
              └──┬──────────┬───────┘
                 │          │
    ┌────────────▼──┐  ┌────▼────────────┐
    │  kamera_modulu│  │  robot_modulu   │
    │  (RealSense + │  │  (Fairino SDK + │
    │   AprilTag +  │  │   Kinematik)    │
    │   Kalman)     │  └─────────────────┘
    └───────────────┘
                 │
    ┌────────────▼──────────────┐  ┌─────────────────────┐
    │     veri_yonetimi.py      │  │    kalibrasyon.py   │
    │  (Veri toplama, raporlama,│  │  (Kalibrasyon motor │
    │   3D harita, grafikler)   │  │   algoritmaları)    │
    └───────────────────────────┘  └─────────────────────┘
```

---

##  Dosya Yapısı

```
calibreV2.1/
├── main.py               # Giriş noktası — PyQt5 uygulamasını başlatır
├── arayuz.py             # GUI: Karşılama ekranı, ana arayüz, butonlar
├── sistem.py             # SistemWorker (QThread): Ana orkestratör
├── kamera_modulu.py      # Intel RealSense + AprilTag tespit + Kalman filtresi
├── robot_modulu.py       # Fairino robot SDK sarmalayıcısı + kinematik
├── kalibrasyon.py        # Kalibrasyon motor algoritmaları (kaba & hassas)
├── veri_yonetimi.py      # Veri toplama, Excel/HTML raporlama, 3D görselleştirme
├── yüklemeEkrani.py      # Açılış yükleme ekranı (donanım testi)
├── config.json           # Robot/kamera/kalibrasyon parametreleri (yapılandırma)
├── arkaplan.jpg          # Karşılama ekranı arka plan görseli
└── Kalibrasyon_Sonuclari/ # (Otomatik oluşur) Kalibrasyon raporları burada saklanır
```

---

## 🔧 Modüller

### `main.py` — Giriş Noktası
PyQt5 `QApplication` oluşturur ve `AnaUygulama` penceresini açar. Programın tek başlatma noktasıdır.

---

### `arayuz.py` — Grafik Kullanıcı Arayüzü

Üç ana ekranı yönetir (QStackedWidget):

| Ekran | Sınıf | Açıklama |
|-------|-------|----------|
| Karşılama | `KarsilamaEkrani` | Yanıp sönen "DEVAM" animasyonu, arka plan görseli |
| Yükleme | `GercekYuklemeEkrani` | Donanım bağlantı testi ekranı |
| Ana Arayüz | `AnaArayuz` | Canlı kamera görüntüsü, log paneli, kontrol butonları, hata grafiği |

**Ana Arayüz Butonları:**

| Buton | İşlev |
|-------|-------|
| `YUKARIDAN TARAMA` | Robotun kaba mesafe taramasını başlatır |
| `YAKIN TARAMA` | Hassas otonom kalibrasyon döngüsünü başlatır |
| `TOOL 1 / TOOL 2` | En iyi bulunan poza robotu gönderir (iki farklı takım ucu) |
| `BUL (583/584/586)` | Robotu belirli bir AprilTag'in üstüne götürür |
| `MERKEZİ BUL` | Üç tag'in geometrik merkezine gider |
| `✅ ONAYLA` | İnsan onayı gereken aşamaları devam ettirir |

---

### `kamera_modulu.py` — Kamera & Algılama Motoru

**`SimpleKalman` sınıfı** — 1-Boyutlu Kalman Filtresi:
- Her AprilTag ekseni (X, Y, Z, Rz) için ayrı Kalman filtresi çalışır
- `R` parametresi (ölçüm gürültüsü) ve `Q` parametresi (süreç gürültüsü) ile ayarlanabilir
- Z ekseni için daha yüksek gürültü toleransı (`R=0.08`), açı için daha hassas (`R=0.03`)

**`Kamera` sınıfı** — RealSense Yöneticisi:
- **Başlangıç:** Kamerayı başlatır, renk+derinlik akışını hizalar, 30 kare ısınma bekler
- **`get_data()`:** Her çağrıda:
  1. Renk + derinlik karesi alır
  2. AprilTag'leri tespit eder (tag36h11 ailesi)
  3. Her tag için `solvePnP` ile 3D poz hesaplar
  4. Kalman filtresiyle gürültüyü yumuşatır
  5. Tag ID 583, 584, 586 arasındaki mesafeleri hesaplar
  6. 3 tag varsa yüzey normalini (Rx, Ry) ve merkez noktasını hesaplar
  7. Görüntü üzerine eksenler, bounding box ve mesafe etiketi çizer
- **`sadece_goruntu=True`:** Robot hareket halindeyken ağır AprilTag analizini atlayıp yalnızca ham görüntü döndürür
- **`log_kaydet()`:** Oturum sonunda ham vs Kalman verilerini CSV ve PNG grafik olarak kaydeder

---

### `robot_modulu.py` — Robot Kontrol Sarmalayıcısı

**`RobotKontrol` sınıfı** Fairino Python SDK'sını sarar:

| Metod | Açıklama |
|-------|----------|
| `baglan()` | RPC bağlantısı kurar, gerçek bağlantıyı `GetProgramState` ile doğrular |
| `pose_al()` | TCP'nin mevcut 6-DoF pozunu alır `[X, Y, Z, Rx, Ry, Rz]` |
| `hareket_et()` | Doğrusal hareket (`MoveL`) komutu gönderir |
| `tage_git()` | Kamera hata vektörünü robot offset komutuna dönüştürür (GAIN=0.3) |
| `tool_z_dalis_hesapla()` | Tool koordinat sisteminde Z ekseninde ilerleme (kinematik dönüşüm) |
| `yonelim_rotasi_olustur()` | ±5° Rx/Ry ızgara tarama noktaları üretir |
| `tool2_havadan_git()` | Tool 2 takım ucunu hedef poza götürür |
| `e_stop_tetikle()` *(sistem.py üzerinden)* | `StopMotion()` ile robotu anında durdurur |

**Kinematik Not:** `tage_git()` kamera-robot eksen farkını `CAM_X_CARPAN`, `CAM_Y_CARPAN` ve opsiyonel `CAM_X_Y_YER_DEGISTIR` parametreleriyle telafi eder.

---

### `sistem.py` — Sistem Orkestratörü (QThread)

**`SistemWorker(QThread)`** arka planda sürekli çalışır ve `run()` döngüsünde `islem_modu` değerine göre davranır:

| `islem_modu` | Açıklama |
|---|---|
| `None` | Yalnızca kamera akışını GUI'ye iletir |
| `YUKARIDAN_TARAMA` | Kaba Z-eşitleme taraması (kalibrasyon motoru) |
| `OTO_KALIBRE` | Tam otonom Coarse-to-Fine kalibrasyon döngüsü |
| `EN_IYI_POZA_GIT` | Daha önce bulunan en iyi poza gider |
| `TOOL2_HAVADAN_GIT` | Tool 2 ile merkeze hizalanır |
| `HEDEF_BUL_KAYDET` | Belirli bir tag'i bulur ve pozunu kaydeder |

**Sinyaller:**

| Sinyal | Taşıdığı Veri |
|--------|---------------|
| `sinyal_kamera` | `np.ndarray` — GUI'deki kamera paneline gider |
| `sinyal_grafik` | `(float, float)` — Hata grafiğini günceller |
| `sinyal_log` | `str` — Log paneline mesaj yazar |
| `sinyal_kalibre_bitti` | Boş — UI kilidini açar |
| `sinyal_tag_z` | `dict` — Her tag'in Z yüksekliği (mm) |
| `sinyal_onay_iste` | `str` — İnsan onay butonunu aktif eder |

---

### `veri_yonetimi.py` — Veri & Raporlama

**`VeriYoneticisi` sınıfı** kalibrasyon sırasında her kare için veri toplar ve işlem bittiğinde otomatik rapor üretir:

| Çıktı | Açıklama |
|-------|----------|
| `tarama_sonuclari.xlsx` | Robot pozu + kamera hataları, tüm kareler |
| `EN_IYI_POZ.txt` | En iyi anın robot koordinatları, geometrik ispat |
| `MERKEZ_EN_IYI_AN.png` | En iyi an kamera fotoğrafı (koordinatlar üst yazılı) |
| `TAG_XXX_DALIS_ANI.png` | Her tag'e inildiğindeki anlık fotoğraf |
| `3D_Uzay_Haritasi.html` | İnteraktif Plotly 3D dijital ikiz haritası |
| `Sinyal_Filtre_Grafigi.html` | Ham vs Filtrelenmiş Z sinyali karşılaştırması |
| `Kalibrasyon_Sureci_Grafigi.html` | 4-panelli yakınsama süreci grafiği |

---

### `kalibrasyon.py` — Kalibrasyon Motorları

İki farklı kalibrasyon stratejisi içerir:

- **Kaba Tarama (`yukaridan_tarama`):** Yukarıdan Z-eşitleyici — yüzey eğimini düzeltmek için Rx/Ry açı taraması yapar
- **Hassas Tarama (`oto_kalibre` — Coarse-to-Fine):** 
  1. Dış merkezin konumunu bulur
  2. Robot ucunu merkeze hizalar (X/Y sapması < tolerans)
  3. Yüzey açısını düzeltir (Rx/Ry < tolerans)
  4. Z mesafesini hedef değere getirir
  5. En iyi poz kaydedilir

---

### `yüklemeEkrani.py` — Açılış Ekranı

Program başlatıldığında kullanıcıya ilerlemeli bir yükleme animasyonu gösterir; aynı anda donanım bağlantılarını test eder.

---

##  Konfigürasyon (`config.json`)

```json
{
    "robot": {
        "ip_adresi": "192.168.58.2",  // Fairino robot IP adresi
        "hiz_limiti": 50.0,            // Hareket hız üst sınırı (%)
        "ivme_limiti": 50.0            // İvme üst sınırı (%)
    },
    "kamera": {
        "hareketli_ortalama_kare_sayisi": 30  // (Eski filtre için, artık Kalman kullanılıyor)
    },
    "kalibrasyon": {
        "hedef_z_mesafesi_mm": 300.0,      // Kamera-yüzey hedef mesafesi
        "sistematik_x_ofset": -3.00,       // Sabit kamera-robot X ekseni ofseti
        "sistematik_y_ofset": -2.00,       // Sabit kamera-robot Y ekseni ofseti
        "tolerans_kaba_merkez_mm": 5.0,    // Kaba merkezleme kabul toleransı
        "tolerans_kaba_aci_derece": 1.5,   // Kaba açı kabul toleransı
        "tolerans_hassas_merkez_mm": 2.0,  // Hassas merkezleme kabul toleransı
        "tolerans_hassas_aci_derece": 0.4, // Hassas açı kabul toleransı
        "tolerans_yukaridan_z_farki_mm": 6.5 // Yukarıdan tarama Z kabul aralığı
    }
}
```

---

## Kurulum & Gereksinimler

### Python Gereksinimleri

```bash
pip install pyrealsense2 numpy opencv-python pupil-apriltags \
            PyQt5 pyqtgraph pandas matplotlib plotly openpyxl
```

### Donanım

- **Intel RealSense D4xx serisi** derinlik kamerası (USB 3.0)
- **Fairino** endüstriyel robot kolu (network üzerinden erişilebilir, IP: `192.168.58.2`)
- **AprilTag (tag36h11)** marker'ları: ID 583, 584, 586 (37mm kare boyutu)
- Ubuntu 20.04+ işletim sistemi

### Fairino SDK

```bash
# SDK yolunun sistem.py içindeki sys.path satırıyla uyuştuğundan emin olun:
# /home/ubuntu/table_verify/fairino-python-sdk-main/linux/fairino
```

---

## Çalıştırma

```bash
cd /home/ubuntu/table_verify/alan_tarama/calibreV2.1
python main.py
```

---

## Kullanım Akışı

```
1. Programı başlat (main.py)
        │
        ▼
2. Karşılama ekranına tıkla
        │
        ▼
3. Yükleme ekranı — kamera ve robot bağlantısı test edilir
        │
        ▼
4. Ana arayüz açılır, canlı kamera akışı başlar
        │
        ├─► YUKARIDAN TARAMA → Kaba Z eşitleme (yüzey eğimi düzeltme)
        │        └─► Tamamlanınca TOOL 1 / TOOL 2 butonları görünür
        │
        ├─► YAKIN TARAMA → Tam otonom Coarse-to-Fine kalibrasyon
        │        └─► Tamamlanınca Kamera / TOOL 2 butonları görünür
        │
        └─► BUL butonları → Robotu tek bir tag'e veya merkeze götürür

5. İşlem biter → Kalibrasyon_Sonuclari/ klasöründe raporlar oluşur
```

### Acil Durdurma
`e_stop_tetikle()` çağrısı (GUI üzerinden) robota anında `StopMotion()` komutu gönderir ve tüm işlemleri dondurur.

---

## Çıktı Dosyaları

Her kalibrasyon oturumu `Kalibrasyon_Sonuclari/<ModAdı>_<Tarih>/` klasöründe saklanır:

```
Kalibrasyon_Sonuclari/
└── Kalibre_Sonucu_20250312_103045/
    ├── tarama_sonuclari.xlsx           # Ham telemetri verisi
    ├── EN_IYI_POZ.txt                  # En iyi pozun metin özeti
    ├── MERKEZ_EN_IYI_AN.png            # En iyi kare fotoğrafı
    ├── TAG_583_DALIS_ANI.png           # Tag bazlı anlık fotoğraflar
    ├── 3D_Uzay_Haritasi.html           # İnteraktif 3D model
    ├── Sinyal_Filtre_Grafigi.html      # Kalman filtre performansı
    └── Kalibrasyon_Sureci_Grafigi.html # Tüm eksenlerin yakınsama grafiği

Kalibrasyon_Sonuclari/
└── Kalman_Log_20250312_103045/         # Kalman vs Ham sinyal kaydı
    ├── kalman_ham_vs_filtre.csv
    ├── kalman_z_ekseni.png
    ├── kalman_x_ekseni.png
    └── kalman_rz_ekseni.png
```

---

##  Önemli Parametreler (Geliştirici Notu)

| Parametre | Konum | Etki |
|-----------|-------|------|
| `GAIN = 0.3` | `robot_modulu.py` | Tag hata → robot offset ölçek faktörü |
| `TAG_SIZE = 0.037` | `kamera_modulu.py` | AprilTag fiziksel boyutu (metre) |
| `R, Q` (Kalman) | `kamera_modulu.py` | Filtre hassasiyeti (Z için R=0.08, Rz için R=0.03) |
| `hedef_z_mesafesi_mm` | `config.json` | Kameranın yüzeye hedef mesafesi |
| `sistematik_x/y_ofset` | `config.json` | Kamera montaj hizasız ofset düzeltmesi |
