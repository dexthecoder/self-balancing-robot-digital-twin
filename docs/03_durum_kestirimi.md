# İP3 — Durum Kestirimi: IMU + Enkoder Füzyonu

Kod: [`src/sbr/sensors.py`](../src/sbr/sensors.py), [`src/sbr/estimation.py`](../src/sbr/estimation.py) · Deney: [`simulation/run_estimation.py`](../simulation/run_estimation.py) · Sonuçlar: [`results/estimation_metrics.md`](../results/estimation_metrics.md), [`results/estimation_robustness.md`](../results/estimation_robustness.md)

## 1. Sensör modeli

| Sensör | Model | Varsayılan değer |
|---|---|---|
| Jiroskop | $g = \dot\theta + b_g + n_g$ | σ = 0.01 rad/s, sabit sapma $b_g$ = 0.02 rad/s (kalibre edilmemiş) |
| İvmeölçer | IMU noktasının özgül kuvveti, gövde ekseninde | σ = 0.05 m/s², IMU yüksekliği h = 0.10 m |
| Enkoder | Motorun gövdeye göre açısı $\varphi - \theta$, kuantize | 1320 sayım/tur (çözünürlük 4.8 mrad) |
| Gecikme | Tüm ölçümler aynı gecikmeyle | Senaryoya göre 0–40 ms |

İvmeölçer yalnızca yerçekimini değil, IMU noktasının doğrusal ivmesini de ölçer:

$$f_x = (\ddot x\cos\alpha + h\ddot\theta\cos\theta - h\dot\theta^2\sin\theta)\cos\theta - (\ddot x\sin\alpha - h\ddot\theta\sin\theta - h\dot\theta^2\cos\theta + g)\sin\theta \;\approx\; \ddot x + h\ddot\theta - g\theta$$

Bu nedenle $\theta_{acc} = \mathrm{atan2}(-f_x, f_z)$ yalnızca robot hareketsizken doğrudur. Dengede duran bir robotta tekerler sürekli ivmelendiği için bu açının hatası tipik olarak 2° RMS mertebesindedir (ölçülen: 2.2°).

## 2. Kestirimciler

| Kestirimci | Durum | Ölçüm modeli | Not |
|---|---|---|---|
| **CF** (tamamlayıcı filtre) | θ (+ x, ẋ enkoderden) | $\hat\theta = a(\hat\theta + g\,\Delta t) + (1-a)\theta_{acc}$, τ_c = 0.5 s | Modelsiz, ~3 µs. Jiroskop sapmasını kestiremez. |
| **KF-tilt** | $[x,\theta,\dot x,\dot\theta,b_g]$ | $[\theta_{acc}, g, \text{enc}]$ doğrusal | Klasik yaklaşım: dinamik ivme, ölçüm gürültüsü kabul edilir |
| **KF** | aynı | $[f_x, g, \text{enc}]$; $f_x = H z + D\tau$ | İvmeölçerin dinamik ivmeye duyarlılığı modelde. $H$ satırı doğrusal olmayan modelin Jacobian'ına eşittir (test edildi) |
| **EKF** | aynı | doğrusal olmayan tahmin (RK4) + doğrusal olmayan $f_x$ | Her adımda sayısal Jacobian, ~300 µs |
| **+GT** (gecikme telafisi) | — | — | Filtre gecikmeli zaman ekseninde güncellenir, çıkış saklanan torklarla şimdiki zamana taşınır |

Gecikme telafisi, Smith öngörücüsünün (Smith, 1957) kestirimciye uygulanmış hâlidir. $d$ örneklik gecikmede filtre $k-d$ anının ölçümünü $k-d$ anına ait önseli (prior) ile düzeltir. Ardından $\tau_{k-d},\dots,\tau_{k-1}$ girişleriyle model üzerinden $k$ anına öngörü yapar.

## 3. Sonuçlar (LQR, D6 senaryosu, 8 s)

| Gecikme | Kestirimci | θ RMSE [°] | Kalıcı salınım [°] | Enerji [J] | Düştü mü |
|---|---|---|---|---|---|
| 0 ms | CF | 0.85 | 0.39 | 0.25 | hayır |
| 0 ms | KF-tilt | 1.11 | 0.24 | 0.35 | hayır |
| 0 ms | **KF** | **0.47** | **0.16** | **0.16** | hayır |
| 0 ms | EKF | 0.47 | 0.15 | 0.15 | hayır |
| 10 ms | CF | 0.84 | 1.90 | 13.5 | hayır |
| 10 ms | KF (telafisiz) | — | — | — | **EVET** |
| 10 ms | **KF+GT** | **0.47** | **0.19** | **0.18** | hayır |
| 20 ms | CF | 1.91 | 5.34 | 25.2 | hayır |
| 20 ms | KF (telafisiz) | — | — | — | **EVET** |
| 20 ms | **KF+GT** | **0.49** | **0.20** | **0.19** | hayır |

![kestirim zaman](../results/kestirim_zaman.png)

Yukarıdaki grafikte robot tek bir yörüngede sürülüyor ve üç kestirimci aynı sensör verisi üzerinde, kontrol döngüsüne katılmadan çalışıyor. D2 hareketinde θ RMSE: CF 1.30°, KF-tilt 1.41°, KF 0.03°. CF ve KF-tilt'in hatası ivmelenme ve yavaşlama evrelerinde 2–3°'ye çıkıyor; bu tam olarak ivmeölçerin dinamik ivmeyi eğim sanmasından kaynaklanıyor. KF'nin neredeyse kusursuz sonucu, burada tesisin modelle özdeş ve torkun tam bilinen olmasına bağlı. Bölüm 4 ve İP7, model uyumsuzluğu olduğunda bu avantajın nasıl kaybolduğunu gösteriyor.

**Bulgular**

1. **İvmeölçer modeli kestirimi belirgin şekilde iyileştiriyor.** θ hatası KF-tilt'te 1.11°, KF'de 0.47°. Sebebi, dinamik ivmenin gürültü olarak değil, modelin bir parçası olarak ele alınması. Kontrol enerjisi de yarıya iniyor.
2. **EKF, KF'ye göre ek fayda sağlamıyor** (0.47° ve 0.47°). Robot dik konum çevresinde (|θ| < 10°) çalıştığı için doğrusal model yeterli. EKF'nin 10 kat fazla hesaplama maliyeti (300 µs, KF'de 30 µs) burada gerekçelendirilemez.
3. **Gecikme telafisi kapalı döngünün gecikme toleransını büyük ölçüde artırıyor.** 20 ms gecikmede CF+LQR 5.3°'lik kalıcı salınım yapıyor ve 25 J harcıyor. KF+GT ise 0.2° salınım ve 0.19 J ile gecikmesiz duruma neredeyse eşit kalıyor. ([`results/sweep_delay_estimator.png`](../results/sweep_delay_estimator.png))
4. **Başarısızlık koşulu: model tabanlı kestirimci, modellenmemiş gecikmeye karşı modelsiz filtreden daha kırılgan.** Gecikmeyi bilmeyen KF düşüyor, aynı koşulda CF düşmüyor. Sebebi şu: KF ölçülen ivmeyi yanlış torka bağlıyor ve bu, yeniliğe (innovation) sistematik bir hata olarak giriyor.

## 4. Sağlamlık: gecikme varsayımı yanlışsa

Kestirimci gecikmeyi 10 ms varsayıyor, gerçek gecikme farklı ([`results/estimation_robustness.md`](../results/estimation_robustness.md)):

| Kontrolcü | Kestirimci | 0 ms | 5 ms | 10 ms | 15 ms | 20 ms |
|---|---|---|---|---|---|---|
| LQR | KF+GT | düştü | düştü | 0.47° | düştü | düştü |
| LQR | KF-tilt+GT | 1.20° | 1.65° | 1.30° | 1.30° | 1.48° |
| LQR-yumuşak | KF-tilt+GT | 1.72° | 1.36° | 1.71° | 1.27° | 1.17° |

Ayrıca gecikme örnekleme periyodunun katı olmadığında (örneğin 17.5 ms) tam ivmeölçer modelli KF+GT, gecikmeyi "bilse" bile düşüyor. Bunun nedeni yarım periyotluk zamanlama hatası. Tork 0.1 N·m değiştiğinde IMU ivmesi yaklaşık 2.2 m/s² sıçrar ($D = B_{\ddot x} + hB_{\ddot\theta} \approx 22$ m/s²/N·m), bu yüzden zamanlama hatası yeniliği büyük ölçüde bozar.

**Ödünleşim:** Tam ivmeölçer modeli doğruluk sağlıyor ama tork–ivme ilişkisinin zamanlamasına ve doğruluğuna bağımlı. Gerçek robotta bu ilişki 12 ms'lik motor gecikmesi nedeniyle bozulur. Gerçek robot tesisinde D3 senaryosu 5 ve 10 ms gecikmeyle LQI, PID ve adaptif kontrolcülerin üçüyle denendi; KF+GT altı koşunun altısında düştü, KF-tilt+GT hiçbirinde düşmedi. "tilt" modeli daha az doğru ama yapısal olarak sağlam. Bu nedenle **entegre sistemde KF-tilt + gecikme telafisi** seçildi.

Bu sonuç bilinen bir teorik uyarının pratik örneğidir: LQR tek başına geniş kararlılık paylarına sahiptir (kazanç payı ∞, faz payı ≥ 60°). Kalman filtresiyle birleştirildiğinde (LQG) bu payların hiçbir garantisi kalmaz (Doyle, 1978). Gözlemcinin model varsayımları ihlal edildiğinde kapalı döngü kararlılığını kaybedebilir.

## 5. Hesaplama maliyeti

| Kestirimci | Ortalama süre (Python) |
|---|---|
| CF | ~3 µs |
| KF / KF+GT | ~30–38 µs |
| EKF / EKF+GT | ~300–390 µs |
