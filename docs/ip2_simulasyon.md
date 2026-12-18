# İP2 — Simülasyon Ortamı

> Sanal iki tekerli platform: yük, zemin ve algılama gecikmesi parametreleri değiştirilebilen,
> bozucu senaryolarıyla tekrarlanabilir deneyler yapılabilen simülasyon.

| | |
|---|---|
| Kod | [`src/sbr/sim/`](../src/sbr/sim/) |
| Tek senaryo | [`simulation/run_scenario.py`](../simulation/run_scenario.py) |
| Tüm deneyler + taramalar | [`simulation/run_all.py`](../simulation/run_all.py) |
| Testler | [`tests/test_sim.py`](../tests/test_sim.py) |
| Çıktılar | [`results/ip2/`](../results/ip2/) |

---

## 1. Simülasyon ortamı seçimi

Önerideki PyBullet yerine **NumPy tabanlı, İP1 modelini doğrudan entegre eden özel bir simülatör**
seçildi:

| Ölçüt | Özel simülatör (seçilen) | PyBullet |
|---|---|---|
| Model şeffaflığı | Denklemler İP1'deki türetmenin aynısı; her terim izlenebilir | Kara kutu temas/çözücü |
| Digital Twin (İP6) | Model–gözlem hatası tam bilinen bir "gerçek" ile ölçülebilir | Model farkı çözücü artefaktlarıyla karışır |
| Parametre değişimi (yük, zemin, gecikme) | Koşu sırasında olayla değiştirilebilir | URDF yeniden yükleme gerekir |
| Kurulum | Saf Python (numpy/scipy/matplotlib) | Windows + Python 3.12 için hazır paket yok (derleyici gerekir) |
| 3B görselleştirme | 2B yan + üst görünüm animasyonu | Var |

İP6'da modelin yetersiz kaldığı koşulları göstermek için "gerçek robot" yerine geçecek daha
zengin bir model (kayma dinamiği, dişli boşluğu, motor elektriksel dinamiği) bu altyapıya
eklenebilir; PyBullet ileride ikinci bir "gerçek" kaynağı olarak eklenebilir.

## 2. Mimari

```
                  ┌───────────────── Simulator.run() ─────────────────┐
 Scenario ──────► │ her kontrol periyodunda (dt_control = 5 ms):      │
  • params        │   1. olaylar (yük/zemin/eğim/gecikme değişimi)    │
  • ground/slope  │   2. SensorSuite.sample()  → Measurement          │
  • sensors       │   3. reference(t)          → Reference            │
  • actuator      │   4. Controller.compute()  → τ_komut              │
  • disturbances  │   5. komut kuyruğu (aktüatör ölü zamanı)          │
  • events        │   6. n × fizik adımı (dt_physics = 1 ms, RK4):    │
  • reference     │        MotorDrive.apply(τ_komut, ω) → τ           │
                  │        WIPModel.derivative(x, τ, bozucu)          │
                  │        SensorSuite.record(), contact() teşhisi    │
                  └───────────────────────┬───────────────────────────┘
                                          ▼
                    SimResult → metrics() · plot_result() · animate() · CSV/NPZ
```

| Modül | Görev |
|---|---|
| [`simulator.py`](../src/sbr/sim/simulator.py) | `Scenario` tanımı, zamanlama, RK4, kayıt, düşme tespiti |
| [`actuators.py`](../src/sbr/sim/actuators.py) | DC motor + sürücü: akım ve gerilim (zıt-EMK) sınırları, enerji |
| [`sensors.py`](../src/sbr/sim/sensors.py) | IMU (jiroskop, ivmeölçer) ve enkoder; gecikme, gürültü, bias, nicemleme |
| [`events.py`](../src/sbr/sim/events.py) | İtme/tork bozucuları; yük, zemin, eğim, gecikme, motor değişim olayları |
| [`scenarios.py`](../src/sbr/sim/scenarios.py) | D1–D6 senaryoları, hareket profilleri, parametre taramaları |
| [`controllers.py`](../src/sbr/sim/controllers.py) | Kontrolcü arayüzü, açık çevrim ve temel LQI |
| [`metrics.py`](../src/sbr/sim/metrics.py) | README §8 metrikleri |
| [`visualize.py`](../src/sbr/sim/visualize.py) | 6 panelli grafik, tarama karşılaştırması, GIF animasyonu |

## 3. Bileşen modelleri

### 3.1 Aktüatör (redüktörlü DC motor)

Sürücünün akım (tork) kontrollü olduğu, elektriksel zaman sabitinin ihmal edilebildiği varsayılır.
İstenen tork $\tau_c$ iki fiziksel sınırla kırpılır:

$$i = \mathrm{sat}_{i_{max}}\!\Big(\frac{\tau_c}{n k_t \eta}\Big),\quad
V = \mathrm{sat}_{V_{bat}}\big(R\,i + k_e n\,\omega_{rel}\big),\quad
i \leftarrow \frac{V - k_e n\,\omega_{rel}}{R},\quad \tau = n k_t \eta\, i$$

Böylece teker hızlandıkça kullanılabilir tork düşer (tork–hız eğrisi). Elektriksel güç
$P = V i$; batarya enerjisi $\int \max(P,0)\,dt$ olarak, mekanik iş $\int \tau\,\omega_{rel}\,dt$
olarak kaydedilir. Komut ile uygulama arasına `ActuatorConfig.delay` kadar ölü zaman eklenebilir.

| Parametre | Değer |
|---|---|
| $R$, $k_t = k_e$, $n$, $\eta$ | 2.5 Ω, 0.010, 30, 0.85 |
| $V_{bat}$, $i_{max}$ | 12 V, 3 A |
| Teker başına $\tau_{max}$ | 0.765 N·m |
| Yüksüz hız | 40 rad/s (1.6 m/s) |
| Enkoder | 1320 sayım/tur (teker milinde) |

### 3.2 Sensörler

Fizik adımında gürültüsüz sinyaller bir geçmiş tamponuna yazılır; kontrol anında her kanal kendi
gecikmesiyle okunur (gecikme çözünürlüğü 1 ms), ardından gürültü/bias/nicemleme eklenir.

| Kanal | Ölçüm denklemi | Bozulmalar |
|---|---|---|
| Jiroskop (pitch) | $\dot\theta$ | beyaz gürültü, sabit bias, bias rastgele yürüyüşü |
| Jiroskop (yaw) | $\dot\psi\cos\theta$ | beyaz gürültü |
| İvmeölçer (x, z) | IMU noktasının özgül kuvveti $\mathbf a - \mathbf g$, gövde eksenlerinde | beyaz gürültü |
| Enkoder (R, L) | $\varphi_i - \theta$ (gövdeye göre teker açısı) | CPR nicemlemesi |
| İdeal durum | gecikmeli gerçek durum (İP3 tamamlanana kadar kontrolcüye verilir) | isteğe bağlı gürültü |

İvmeölçer modeli doğrusal ivmeyi de içerdiği için, hızlanırken ivmeölçerden hesaplanan eğim açısı
yanlıdır. Bu, İP3'teki tamamlayıcı/Kalman filtresinin neden gerekli olduğunu gösterir.

### 3.3 Zemin, eğim ve bozucular

- **Zemin hazır ayarları** (`GROUNDS`): beton, parke, halı, çim, buz. Her biri sürtünme katsayısı
  $\mu$, yuvarlanma direnci $c_{rr}$ ve viskoz sönüm $b_g$ içerir.
- **Eğim**: sabit açı ya da konuma bağlı profil $\alpha(X)$ (ör. `ramp_slope(0.6, 1.6, 8°)`).
- **Bozucular**: `Push` (gövdeye yatay itme: kuvvet, süre, yükseklik), `PitchTorquePulse`,
  `YawTorquePulse`.
- **Olaylar** (koşu sırasında parametre değişimi): `SetPayload`, `SetGround`, `SetSlope`,
  `SetSensorDelay`, `SetMotor` (ör. batarya gerilimi düşmesi).
- **Model geçerlilik izleme**: her fizik adımında gereken teğetsel kuvvet / $\mu N$ oranı ve normal
  kuvvet hesaplanır; oran > 1 kayma olarak sayılır (İP1 §11).

### 3.4 Kontrolcü arayüzü ve temel kontrolcü

```python
class Controller(ABC):
    def reset(self, dt): ...
    def compute(self, t, meas: Measurement, ref: Reference) -> np.ndarray:  # [τ_R, τ_L]
```

İP4'ün kontrolcüleri (PID, LQR, MPC) ve İP5'in adaptif kontrolcüsü bu arayüzü uygulayacaktır.
Ortamı sınamak için iki kontrolcü vardır:

- `ZeroController`: tork vermez (açık çevrim kararsızlığı).
- `BaselineLQR`: **nominal** düz-zemin modelinden tasarlanmış ayrık LQR + konum integrali (LQI);
  Q, R Bryson kuralıyla seçilmiştir. Robotun gerçek parametreleri senaryoda değişse de kontrolcü
  nominal kalır; bu, D4/D5'te model uyumsuzluğunun etkisini görünür kılar.

## 4. Değiştirilebilir parametreler

| Grup | Nerede | Örnek |
|---|---|---|
| Robot geometrisi/kütle | `RobotParams`, `--robot` | `--robot l=0.15 --robot m_b=1.5` |
| Yük | `SetPayload` olayı, `RobotParams.with_payload()` | D4: `--set mass=1.5 --set height=0.3` |
| Zemin | `Scenario.ground`, `SetGround` | D5: `--set ground=buz` |
| Eğim | `Scenario.slope`, `SetSlope`, `ramp_slope()` | D5: `--set slope_deg=12` |
| Algılama gecikmesi / gürültü | `SensorConfig`, `SetSensorDelay` | D6: `--set delay_ms=20 --set noise_scale=2` |
| Aktüatör ölü zamanı / modeli | `ActuatorConfig(delay, model)` | `ideal` ya da `dc` |
| Motor | `MotorParams`, `SetMotor` | `SetMotor(3.0, {"V_bat": 9.0})` |
| Zamanlama | `Scenario.dt_physics`, `dt_control` | 1 ms / 5 ms |
| Tekrarlanabilirlik | `Scenario.seed` | aynı tohum → bit düzeyinde aynı sonuç |

## 5. Deney senaryoları

| # | Senaryo | Varsayılan | Tarama |
|---|---|---|---|
| ACIK | Kontrolsüz düşme | θ₀ = 2° | — |
| D1 | Başlangıçta dengelenme | θ₀ = 10° | θ₀ ∈ {5, 10, 15, 20, 25}° |
| D2 | Hız/konum takibi | 1 s bekle → 1.5 m ilerle → 90° dön → 1 m ilerle | v_max ∈ {0.2, 0.4, 0.6, 0.8} m/s |
| D3 | İtme sonrası toparlanma | t=1 s +8 N × 100 ms, t=6 s −8 N (20 cm yükseklikte) | F ∈ {4, 8, 10, 12, 16} N |
| D4 | Yük değişimi | t=1 s +0.8 kg @ 25 cm, t=3 s 10 N itme, t=5 s yük kaldırılır | m ∈ {0, 0.5, 1, 1.5, 2} kg |
| D5 | Zemin değişimi | 0.3 m/s ile 2.5 m; X∈[0.6,1.6] m'de 8° rampa; t≈6 s zemin → halı | α ∈ {0, 5, 10, 15}° |
| D6 | Algılama gecikmesi | 10 ms gecikme + gürültü, t=1.5 s 10 N itme | gecikme ∈ {0, 5, 10, 15, 20, 30} ms |

## 6. Metrikler

`SimResult.metrics()` (README §8):

| Metrik | Anahtar |
|---|---|
| Eğim açısı RMS / maksimum sapma (θ − θ*) | `egim_rms_deg`, `egim_max_deg` |
| Yerleşme süresi (±1°, `settle_from` anından itibaren) | `yerlesme_s` |
| Konum / hız takip hatası | `konum_rms_m`, `konum_son_hata_m`, `hiz_rms_mps` |
| Sapma açısı takip hatası | `sapma_rms_deg` |
| Enerji: batarya ve ∫τ·ω dt | `enerji_elek_J`, `enerji_mek_J` |
| Tork (max, RMS) | `tork_max_Nm`, `tork_rms_Nm` |
| Kontrolcü hesaplama süresi | `kontrol_sure_ort_us`, `kontrol_sure_max_us` |
| Kayma (model geçerliliği) | `kayma_orani_max`, `kayma_suresi_s` |
| Düşme | `dustu`, `dusme_ani_s` |

## 7. Kullanım

```bash
# Tek senaryo (grafik results/ip2/ altına)
python simulation/run_scenario.py D1
python simulation/run_scenario.py D3 --set force=12 --animate
python simulation/run_scenario.py D5 --set slope_deg=12 --set ground=buz --show
python simulation/run_scenario.py D6 --set delay_ms=20 --csv
python simulation/run_scenario.py ACIK
python simulation/run_scenario.py D4 --list        # senaryonun parametreleri

# Tüm senaryolar + parametre taramaları + özet CSV
python simulation/run_all.py --animate
```

Python'dan:

```python
from sbr.model import DEFAULT_PARAMS
from sbr.sim import BaselineLQR, Push, Scenario, SetGround, simulate
from sbr.sim.visualize import plot_result

sc = Scenario("deneme", duration=6, x0={"theta": 0.1}, ground="parke",
              disturbances=[Push(2.0, force=6.0)], events=[SetGround(4.0, "buz")])
res = simulate(sc, BaselineLQR(DEFAULT_PARAMS))
print(res.metrics())
plot_result(res, "deneme.png")
```

## 8. Sonuçlar (temel LQI kontrolcüsü)

Tüm sayılar `python simulation/run_all.py --animate` çıktısıdır ([`results/ip2/ozet.csv`](../results/ip2/ozet.csv)).
Kontrolcü her koşuda **nominal** parametrelerle tasarlanmış aynı `BaselineLQR`'dır.
"Yerleşme" = θ − θ*'ın ±1° bandına kalıcı girme süresi (`settle_from` anından itibaren); NaN, pencere
bitene kadar banda kalıcı girmediği anlamına gelir.

### 8.1 Varsayılan senaryolar

| Senaryo | Sonuç | Maks. eğim | Yerleşme | Konum RMS | Maks. tork | Batarya enerjisi | Maks. µ kullanımı |
|---|---|---|---|---|---|---|---|
| ACIK — kontrolsüz | **düştü** (0.46 s) | 44.5° | — | — | 0 | 0 | 0.19 |
| D1 — θ₀ = 10° | dengede | 10.0° | 0.59 s | 1.9 cm | 0.765 N·m (doyum) | 0.51 J | 1.03 |
| D2 — takip + 90° dönüş | dengede | 5.8° | 0.78 s | 8.3 cm | 0.046 N·m | 3.02 J | 0.10 |
| D3 — ±8 N itme | dengede | 20.8° | 3.20 s | 16.2 cm | 0.50 N·m | 7.15 J | 0.93 |
| D4 — +0.8 kg yük | dengede | 13.7° | 0 s | 5.9 cm | 0.36 N·m | 1.84 J | 0.45 |
| D5 — 8° rampa + halı | dengede | 12.8° | 13.7 s | 20.0 cm | 0.11 N·m | 10.66 J | 0.21 |
| D6 — 10 ms gecikme | dengede | 28.0° | 3.65 s | 20.1 cm | 0.765 N·m (doyum) | 5.91 J | 1.41 |

Kontrolcü hesaplama süresi ortalama ~55 µs (5 ms periyodun %1'i); simülasyon gerçek zamandan
yaklaşık 1–2 kat hızlı çalışır.

![D2](../results/ip2/D2_hiz_konum_takibi.png)

Animasyonlar: [D2](../results/ip2/D2_hiz_konum_takibi.gif) ·
[D3](../results/ip2/D3_itme_toparlanma.gif) · [D5](../results/ip2/D5_zemin_degisimi.gif)

### 8.2 Parametre taramaları — "parametre değişince davranış nasıl değişiyor?"

| Tarama | Gözlem |
|---|---|
| **D1** θ₀ = 5…25° | Hepsi dengelenir; yerleşme 0.09 → 1.02 s. θ₀ ≥ 10°'de tork doyuma girer ve sürtünme kullanım oranı anlık olarak ~1'e ulaşır (kayma sınırında). |
| **D2** v_max = 0.2…0.8 m/s | Maks. eğim 3.7° → 7.4°: robot hızlanmak için önce öne eğilmek zorundadır (eksik tahrik). |
| **D3** F = 4…16 N (100 ms) | 10 N'a kadar toparlanır (maks. eğim 26.6°); **12 N ve üstünde düşer** — tork doyumu kontrol otoritesini sınırlar. |
| **D4** yük 0…2 kg (25 cm) | Aynı 10 N itmede maks. eğim 26.6° → 8.5°: ağır robot aynı impulsla daha az hızlanır. Nominal kontrolcü 2 kg'lık (gövdenin %167'si) uyumsuzlukta bile kararlı kalır. |
| **D5** eğim 0…15° | Hepsi tırmanır; enerji 3.7 → 17.2 J, maks. eğim 4.5° → 22.2°. Rampada integral birikmesi nedeniyle konum aşımı ve uzun yerleşme (~14 s) görülür. |
| **D6** gecikme 0…30 ms | ≤ 10 ms: performans neredeyse aynı. **15 ms: düşmez ama ~10 Hz, doymuş torkla sınır çevrimine girer** (enerji 5.9 → 180 J, 3.2 s kayma). **≥ 20 ms: itmeden önce bile salınır ve itmede düşer.** |

![D6 taraması](../results/ip2/tarama_D6.png)

**Çıkarımlar (İP3–İP5 için):**

1. Kararsız kutbun zaman sabiti 116 ms olduğundan, bu kontrolcünün tolere ettiği algılama gecikmesi
   ~10–15 ms'dir. İP3'teki kestiricinin (filtre fazı + örnekleme) toplam gecikmesi bu bütçenin
   altında kalmalıdır.
2. Tork doyumu itme toleransını belirler; MPC'nin (İP4) kısıtları açıkça ele alması burada fark
   yaratabilir.
3. Eğim ve yük, kontrolcünün nominal modelini bozar; sabit kazançlı kontrolcü kararlı kalsa da
   performans düşer (yerleşme, enerji). Bu, İP5'teki çevrim içi parametre kestiriminin gerekçesidir.
4. Kaygan zeminde (D5, `ground=buz`) ve büyük gecikmede kayma metrikleri yükselir; bu koşullarda
   İP1 modelinin "kaymadan yuvarlanma" varsayımı bozulur (İP6 için aday koşul).

## 9. Doğrulama

[`tests/test_sim.py`](../tests/test_sim.py) — 25 test:

- Aktüatör: akım sınırı, zıt-EMK ile tork düşüşü, yüksüz hızda sıfır tork, ideal model.
- Sensörler: durağan eğik robotta ivmeölçerin yerçekimi eğimini ölçmesi, gecikmenin doğru örneği
  döndürmesi, enkoder nicemlemesi.
- Simülatör: açık çevrimde RK4 sonucunun `solve_ivp` (rtol 10⁻¹⁰) ile 10⁻⁵ içinde örtüşmesi,
  aynı tohumla bit düzeyinde tekrarlanabilirlik, yük olayının kütleyi değiştirip geri alması,
  buzda kayma tespiti, aktüatör ölü zamanı, tüm varsayılan senaryoların düşmeden tamamlanması,
  büyük gecikmenin kararlılığı bozması.

## 10. Sınırlamalar ve sonraki adımlar

- Kontrolcü İP3 tamamlanana kadar **gecikmeli/gürültülü gerçek durumu** kullanır; ham IMU/enkoder
  ölçümleri zaten üretilmekte ve kaydedilmektedir (`gyro`, `accel`, `enc`). İP3'te bunlardan durum
  kestirimi yapılacaktır.
- Kayma tespit edilir ama kayma dinamiği modellenmez (İP1 §11).
- Görselleştirme 2B'dir (yan + üst görünüm).
- `BaselineLQR` ortamın doğrulanması içindir; rampada integral birikmesi (windup) ve yavaş konum
  toparlanması gibi zayıflıkları İP4'teki kontrolcü karşılaştırmasının başlangıç noktasıdır.
