# Self-Balancing Robot with System Identification and Digital Twin

> **Robot Tasarımı ve Uygulamaları — 2026-2027**
> **Grup ID:** G13 · **Konu No:** 08 · **Proje Alanı:** Dynamic Modeling & Adaptive Control

---

## 1. Proje Adı, Konu Numarası ve Grup Üyeleri

| Alan | Bilgi |
|---|---|
| Proje Adı | Self-Balancing Robot with System Identification and Digital Twin |
| Konu No | 08 |
| Proje Alanı | Dynamic Modeling & Adaptive Control |
| Grup ID | G13 |

| # | Ad Soyad | Öğrenci No | E-posta | Rol | CV |
|---|---|---|---|---|---|
| 1 | Polat Ceylan | 032390025 | 032390025@ogr.uludag.edu.tr | Proje koordinasyonu, sistem entegrasyonu, Digital Twin | [cv/](cv/) |
| 2 | Ahmet Şahin Yılmaz | 032390070 | 032390070@ogr.uludag.edu.tr | Dinamik modelleme, simülasyon ortamı | [cv/](cv/) |
| 3 | Yusuf Cihan Yılmaz | 032390079 | 032390079@ogr.uludag.edu.tr | Sensör modeli, durum kestirimi | [cv/](cv/) |
| 4 | Yusuf İslam Çelik | 032390060 | 032390060@ogr.uludag.edu.tr | Kontrolcü tasarımı (PID, LQR, MPC) | [cv/](cv/) |
| 5 | Abdullah Eren Korkmaz | 032390041 | 032390041@ogr.uludag.edu.tr | Sistem tanılama, adaptif kontrol | [cv/](cv/) |

### Görev Dağılımı

Her iş paketinin bir sorumlusu var. Sorumlu kişi o bölümün tasarım kararlarından, deneylerinden, ilgili rapor bölümünden ve sunumdaki anlatımından sorumludur. Teorik rapor, ortak deney tasarımı (D1–D6) ve sonuçların yorumlanması tüm grubun ortak çalışmasıdır.

| İş paketi | Sorumlu | Kod | Belge |
|---|---|---|---|
| İP1 — Dinamik modelleme | Ahmet Şahin Yılmaz | `src/sbr/dynamics.py`, `params.py` | [01_dinamik_model.md](docs/01_dinamik_model.md) |
| İP2 — Simülasyon ortamı ve senaryolar | Ahmet Şahin Yılmaz | `simulator.py`, `scenarios.py`, `metrics.py` | [02_kontrol.md](docs/02_kontrol.md) §1 |
| İP3 — Durum kestirimi | Yusuf Cihan Yılmaz | `sensors.py`, `estimation.py` | [03_durum_kestirimi.md](docs/03_durum_kestirimi.md) |
| İP4 — Kontrol (PID, LQR, LQI, MPC) | Yusuf İslam Çelik | `controllers/pid.py`, `lqr.py`, `mpc.py` | [02_kontrol.md](docs/02_kontrol.md) |
| İP5 — Sistem tanılama ve adaptif kontrol | Abdullah Eren Korkmaz | `sysid.py`, `controllers/adaptive.py` | [04_sistem_tanilama_adaptif.md](docs/04_sistem_tanilama_adaptif.md) |
| İP6 — Digital Twin doğrulaması | Polat Ceylan | `digital_twin.py` | [05_digital_twin.md](docs/05_digital_twin.md) |
| İP7 — Entegrasyon, deneyler ve rapor | Polat Ceylan (koordinasyon), tüm grup | `simulation/`, `results/` | [RAPOR.md](docs/RAPOR.md) |

---

## 2. Amaç, Problem Tanımı ve Proje Kapsamı

### Problem Tanımı
İki teker üzerinde dengede kalan bir robot, farklı yükler taşırken ya da zemin özellikleri değişirken hareket ederek belirlenmiş hedeflere ulaşmalıdır. Başlangıçta kullanılan nominal model gerçekçi sapmalar içerebilir; kütle dağılımı, sürtünme ve algılama gecikmesi değiştiğinde sabit kontrol ayarları her zaman yeterli olmayacaktır.

Sistemin **kararlılığı**, **hareket kabiliyeti** ve **enerji tüketimi** arasında oluşan ödünleşimler projenin temel mühendislik problemidir.

### Amaç
- İki tekerli ters sarkaç (wheeled inverted pendulum) robotun dinamik modelini çıkarmak,
- Çevrim içi durum kestirimi, kontrol ve parametre güncelleme unsurlarını tek bir sistemde birleştirmek,
- Digital Twin yaklaşımının robot davranışını tahmin etmede ve tasarım kararlarını test etmede nasıl kullanılabileceğini araştırmak.

### Kapsam ve İş Paketleri

| İP | İş Paketi | İçerik |
|---|---|---|
| İP1 | Dinamik Modelleme | Lagrange/Newton-Euler ile doğrusal olmayan model, state-space gösterimi, denge noktası etrafında doğrusallaştırma |
| İP2 | Simülasyon Ortamı | Sanal iki tekerli platform, yük/zemin/gecikme parametrelerinin değiştirilebilmesi, bozucu (disturbance) senaryoları |
| İP3 | Durum Kestirimi | IMU + enkoder füzyonu (Complementary / Kalman Filter), algılama gecikmesi ve gürültü modeli |
| İP4 | Kontrol | PID, LQR ve MPC kontrolcülerinin tasarımı ve karşılaştırılması |
| İP5 | Sistem Tanılama ve Adaptif Kontrol | Çevrim içi parametre kestirimi (ör. RLS), model güncelleme, adaptif kontrol |
| İP6 | Digital Twin Doğrulaması | Fiziksel model ile gözlenen davranış arasındaki hatanın ölçülmesi, modelin yetersiz kaldığı koşulların gösterilmesi |
| İP7 | Deneyler ve Rapor | Tekrarlanabilir deney senaryoları, metrikler, karşılaştırmalı teorik rapor |

### Beklenen Çalışan Simülasyon
- Sanal iki tekerli platformun başlangıçta dengelenmesi,
- İleri-geri hareket ve hedef hız/konum değişikliklerinin izlenmesi,
- Beklenmeyen dış etkilerden (itme, eğim, yük değişimi) sonra dengenin korunması,
- Parametreler değiştiğinde kontrol davranışının nasıl farklılaştığının izlenebilmesi,
- Farklı tasarım seçimlerinin güvenli hareket ve denge üzerindeki sonuçlarını karşılaştırmaya uygun tekrarlanabilir deneyler.

---

## 3. Kullanılacak Yöntemler ve Algoritmalar

| Konu | Yöntem / Algoritma |
|---|---|
| Modelleme | Nonlinear Dynamics, State-Space Modeling, Linearization |
| Sistem Tanılama | Least Squares / Recursive Least Squares (RLS), çevrim içi parametre kestirimi |
| Durum Kestirimi | Complementary Filter, Kalman Filter / Extended Kalman Filter |
| Kontrol | PID, Linear Quadratic Regulator (LQR), Model Predictive Control (MPC), Adaptive Control |
| Digital Twin | Model–gözlem hata metrikleri, model güncelleme ve doğrulama |

---

## 4. Yöntem Seçim Gerekçeleri ve Alternatifler

Kontrol yaklaşımları yalnızca hata azaltma açısından değil; **kararlılık**, **disturbance rejection**, **model belirsizliği** ve **hesaplama maliyeti** açısından da değerlendirilecektir.

| Yöntem | Avantaj | Dezavantaj |
|---|---|---|
| PID | Basit, hızlı ayarlanır, düşük hesaplama maliyeti | Çok değişkenli sistemde (açı + konum) koordinasyon zor, model değişimine duyarlı |
| LQR | Çok değişkenli optimal kontrol, sistematik tasarım | Doğrusallaştırılmış modele bağlı, kısıtları doğrudan ele almaz |
| MPC | Kısıtları (motor torku, açı sınırı) doğrudan ele alır | Yüksek hesaplama maliyeti, modele bağımlı |
| Adaptive Control | Kütle/sürtünme değişimine uyum sağlar | Kararlılık analizi daha karmaşık, yakınsama süresi |

> Seçilen modelin varsayımları ve başarısız olduğu koşullar [docs/](docs/) altındaki raporda kanıtlarla tartışılacaktır.

---

## 5. Sistem Mimarisi ve Temel Çalışma Akışı

```
                ┌──────────── Robot (fiziksel sistem / simülasyon) ────────────┐
  Referans      │                                                              │
 (konum, hız) ─►│  Kontrolcü ──τ──► Motorlar ──► Gövde + tekerler              │
                │  PID / LQR / LQI     (tork sınırı,     ▲ bozucular:          │
                │  MPC / Adaptif        tork–hız eğrisi) │ itme, eğim, yük      │
                │      ▲                                 ▼                     │
                │      │ ŝ        Sensörler: IMU (jiroskop + ivmeölçer),       │
                │      │          enkoder  — gecikme ve gürültü ile            │
                │  Durum kestirimi ◄──────────────────────┘                    │
                │  (KF + gecikme telafisi)                                     │
                │      │                                                       │
                │      ▼                                                       │
                │  Sistem tanılama (RLS) ──► kazanç güncelleme (adaptif LQR)   │
                └──────┬───────────────────────────────────────────────────────┘
                       │ parametre kestirimleri, komutlar, ölçümler
                       ▼
                ┌──────────────── Digital Twin ────────────────┐
                │ doğrusal olmayan model (İP1) + güncel        │
                │ parametreler → davranış öngörüsü, model–     │
                │ gözlem hatası, tasarım kararlarının denenmesi│
                └──────────────────────────────────────────────┘
```

Detaylı diyagramlar: [docs/](docs/)

---

## 6. Geliştirme Araçları / Simülasyon Ortamı

| Araç | Kullanım |
|---|---|
| Python 3.10+ (geliştirmede 3.13) | Ana geliştirme dili |
| NumPy, SciPy | Dinamik model, RK4 simülatörü, doğrusallaştırma, LQR (Riccati çözümü) |
| Matplotlib | Grafikler ve sonuç görselleştirme |
| CVXPY | MPC optimizasyon problemi |
| pytest | Model ve kontrolcü doğrulama testleri |
| Git / GitHub | Sürüm kontrolü ve ilerleme takibi |

> **Simülasyon ortamı:** Kendi yazdığımız NumPy tabanlı doğrusal olmayan simülatör (1 kHz RK4, 200 Hz kontrol). PyBullet'ın Windows/Python 3.13 için hazır paketi bulunmadığından ve "gerçek" tesisin nominal modelden hangi bakımdan saptığını bilinçli olarak belirleyebilmek için bu yol seçildi. Gerekçe: [docs/02_kontrol.md](docs/02_kontrol.md).

---

## 7. Kurulum ve Projeyi Çalıştırma

```bash
git clone https://github.com/dexthecoder/self-balancing-robot-digital-twin.git
cd self-balancing-robot-digital-twin
python -m venv .venv
# Windows: .venv\Scripts\activate   |   Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
pip install -e .                       # src/sbr paketini kurar
```

```bash
python -m pytest                        # 58 test: model, simülatör, kestirim, kontrol, RLS
python simulation/run_all.py            # tüm deneyler + animasyonlar → results/ (~15 dk)
python simulation/run_all.py --quick    # MPC'siz hızlı tur
```

Tek tek çalıştırmak için:

| Komut | Ne üretir |
|---|---|
| `python simulation/run_experiments.py` | D1–D6 × {PID, LQR, LQI, MPC, Adaptif} karşılaştırması (İP4) |
| `python simulation/sweep.py all` | Gecikme / itme / yük taramaları (başarısızlık sınırları) |
| `python simulation/run_estimation.py` | CF, KF, EKF, gecikme telafisi karşılaştırması (İP3) |
| `python simulation/run_adaptive.py` | RLS tanılama ve adaptif LQR deneyleri (İP5) |
| `python simulation/run_digital_twin.py` | Twin öngörü hatası, model güncelleme, doğrusallaştırma sınırı (İP6) |
| `python simulation/run_integrated.py` | Tam zincir: twin öngörüsü vs "gerçek robot" (İP7) |
| `python simulation/animate.py -s D3 D4` | Çalışan simülasyonun GIF animasyonları |

| Klasör / dosya | İçerik |
|---|---|
| `src/sbr/params.py` | Nominal parametreler ve "gerçek robot" tesisi (`REAL_ROBOT`) |
| `src/sbr/dynamics.py` | Doğrusal olmayan model, doğrusallaştırma, denge analizi (İP1) |
| `src/sbr/simulator.py`, `scenarios.py`, `metrics.py` | Simülatör, D1–D6 senaryoları, metrikler (İP2) |
| `src/sbr/sensors.py`, `estimation.py` | IMU/enkoder modeli; CF, KF, EKF, gecikme telafisi (İP3) |
| `src/sbr/controllers/` | Kaskad PID, LQR/LQI, MPC (İP4), adaptif LQR (İP5) |
| `src/sbr/sysid.py` | RLS ile çevrim içi parametre kestirimi (İP5) |
| `src/sbr/digital_twin.py` | Digital Twin ve doğrulama metrikleri (İP6) |
| `docs/RAPOR.md` | **Teorik rapor** (tüm iş paketleri, karşılaştırmalar, başarısızlık analizi) |
| `docs/01_…05_*.md` | İş paketi ayrıntıları |

---

## 8. Test, Deney, Metrik ve Örnek Çıktılar

### Deney Senaryoları
| # | Senaryo | Değişen Parametre |
|---|---|---|
| D1 | Başlangıçta dengelenme | Başlangıç eğim açısı |
| D2 | Hedef hız/konum takibi | Referans profili |
| D3 | Dış itme sonrası toparlanma | Bozucu kuvvet büyüklüğü |
| D4 | Yük değişimi | Gövde kütlesi / ağırlık merkezi yüksekliği |
| D5 | Zemin değişimi | Sürtünme katsayısı, eğim |
| D6 | Algılama gecikmesi | Sensör gecikmesi ve gürültü |

### Metrikler
- Eğim açısı RMS hatası, maksimum sapma
- Yerleşme süresi, aşım (overshoot)
- Konum/hız takip hatası
- Enerji tüketimi (∫ τ·ω dt)
- Kontrolcü hesaplama süresi
- Digital Twin model–gözlem hatası (h-adım-ileri öngörü RMSE, uyum %)

Tüm sonuçlar ve grafikler: [results/](results/) · Yorumlar: [docs/RAPOR.md](docs/RAPOR.md)

### Öne Çıkan Sonuçlar

![Robot animasyonu — itme sonrası toparlanma](results/animasyon_D3_lqi.gif)

| Soru | Sonuç |
|---|---|
| Hangi kontrolcü en iyi? | Önceliğe bağlı. Dengelenme hızında PID (0.28 s), enerjide LQR, konum doğruluğunda LQI/MPC (D2: 3.7 cm), büyük itmede MPC (18 N'ı karşılıyor, LQI 18 N'da düşüyor) |
| Gecikme ne kadar kritik? | Telafisiz kontrolcüler 7.5–10 ms'nin üstünde kalıcı salınıma giriyor. Gecikme telafili Kalman filtresi 20 ms'de salınımı 5.3°'den 0.2°'ye indiriyor |
| Model tabanlı yöntemlerin riski? | Gecikme varsayımı yanlışsa ya da motor dinamiği modellenmemişse tam modelli KF düşüyor, modelsiz CF düşmüyor |
| Parametreler kestirilebiliyor mu? | İdeal ölçümle evet (M ve l'de %0.4–3.5 hata). Gürültülü ölçümde errors-in-variables yanlılığı nedeniyle kütle ~%60 düşük çıkıyor |
| Adaptif kontrol işe yarıyor mu? | İdeal ölçümle, sabit LQI'nin düştüğü 1 kg'lık yükü taşıyor. Gerçekçi algılamada güvenlik kapıları adaptasyonu engelliyor: zarar yok, fayda da yok |
| Model güncelleme ne zaman faydalı? | Parametrik uyumsuzlukta twin hatası 16–190 kat azalıyor. Yapısal uyumsuzlukta (motor gecikmesi) azalmıyor |
| Digital Twin tasarım aracı olarak güvenilir mi? | Düşme öngörüsü 30/30, kontrolcü sıralaması ρ = 0.73, en iyi kontrolcü 13/18 durumda doğru |

---

## 9. Yol Haritası ve Düzenli İlerleme Günlüğü

### Yol Haritası
- [x] Dinamik model ve doğrusallaştırma (İP1)
- [x] Simülasyon ortamının kurulması (İP2)
- [x] PID ve LQR kontrolcüleri (İP4)
- [x] Durum kestirimi (İP3)
- [x] MPC kontrolcüsü (İP4)
- [x] Sistem tanılama ve adaptif kontrol (İP5)
- [x] Digital Twin doğrulaması (İP6)
- [x] Deneyler, karşılaştırma ve teorik rapor (İP7)

> **Çalışma sırası hakkında:** Kontrolcüler (İP4, PID/LQR) durum kestiriminden (İP3) önce geliştirildi. Kestirimcinin etkisi ancak robotu dengede tutan bir kontrol döngüsü içinde ölçülebildiği için bu sıra seçildi. Doğrusal sistemlerde ayırma ilkesi buna izin verir. Simülatör, kestirimci sonradan takılabilecek şekilde tasarlandı. MPC ise kestirim hazır olduktan sonra eklendi.

### İlerleme Günlüğü

| Tarih | Yapılan Çalışma | Mevcut Durum / Sorun | Sonraki Adım |
|---|---|---|---|
| 2026-11-20 | Grup oluşturuldu, Konu 08 seçildi, GitHub deposu ve klasör yapısı hazırlandı | Repo iskeleti hazır | Dinamik modelin çıkarılması ve simülasyon ortamının kurulması |
| 2026-11-21 | Depo GitHub'a yüklendi, depo linki kayıt formuna eklenmek üzere hazırlandı | Repo yapısı rehbere uygun | Üyelerin CV'lerinin `cv/` klasörüne eklenmesi |
| 2026-12-17 | İP1: Lagrange ile doğrusal olmayan model, doğrusallaştırma, denge analizi. İP2: simülatör ve D1–D6 senaryoları. İP4: kaskad PID, LQR, LQI. İlk deneyler ve parametre taramaları | Kontrolcüler tüm senaryolarda dengede. ~10 ms üzeri algılama gecikmesinde kalıcı salınım başlıyor. Eğimde LQR kalıcı konum hatası bırakıyor. PyBullet kurulamadı, kendi simülatörümüz kullanılıyor | İP3: IMU/enkoder modeli ve Kalman filtresi; MPC tasarımı |
| 2026-12-19 | İP3: sensör modeli, CF/KF/EKF ve gecikme telafisi. İP4: kısıtlı MPC. İP5: RLS tanılama ve adaptif LQR. İP6: Digital Twin doğrulaması ve "gerçek robot" tesisi. İP7: entegre sistem deneyleri, animasyonlar, teorik rapor (docs/RAPOR.md) | Tüm iş paketleri tamamlandı, 58 test geçiyor. Açık sorunlar: gürültülü ölçümle RLS yanlılığı, MPC'nin Python'daki hesaplama süresi (~5 ms), motor dinamiğinin modelde olmaması | Raporun grupça gözden geçirilmesi, sunum hazırlığı, CV'lerin eklenmesi |

---

## 10. Araştırma Kaynakları ve Referanslar

Tam liste (18 kaynak): [references/README.md](references/README.md). Başlıcaları:

1. F. Grasser vd., "JOE: A Mobile, Inverted Pendulum," *IEEE Trans. Industrial Electronics*, 49(1), 2002.
2. B. D. O. Anderson, J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice Hall, 1990.
3. J. B. Rawlings, D. Q. Mayne, M. M. Diehl, *Model Predictive Control*, 2nd ed., Nob Hill, 2017.
4. R. E. Kalman, "A New Approach to Linear Filtering and Prediction Problems," *J. Basic Engineering*, 82(1), 1960.
5. J. C. Doyle, "Guaranteed Margins for LQG Regulators," *IEEE Trans. Automatic Control*, 23(4), 1978.
6. L. Ljung, *System Identification: Theory for the User*, 2nd ed., Prentice Hall, 1999.
7. K. J. Åström, B. Wittenmark, *Adaptive Control*, 2nd ed., Addison-Wesley, 1995.
8. F. Tao vd., "Digital Twin in Industry: State-of-the-Art," *IEEE Trans. Industrial Informatics*, 15(4), 2019.

---

## Klasör Yapısı

```
├── README.md          Proje tanıtımı ve takip
├── src/               Kaynak kodlar
├── simulation/        Çalışan simülasyon
├── docs/              Rapor ve diyagramlar
├── results/           Test çıktıları
├── cv/                Tüm grup üyelerinin CV'leri
├── requirements.txt   Yazılım bağımlılıkları
├── assets/            Görseller ve veri kaynakları
└── references/        Araştırma kaynakları ve referanslar
```
