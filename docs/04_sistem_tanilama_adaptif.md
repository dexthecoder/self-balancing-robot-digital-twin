# İP5 — Sistem Tanılama (RLS) ve Adaptif Kontrol

Kod: [`src/sbr/sysid.py`](../src/sbr/sysid.py), [`src/sbr/controllers/adaptive.py`](../src/sbr/controllers/adaptive.py) · Deney: [`simulation/run_adaptive.py`](../simulation/run_adaptive.py) · Sonuçlar: [`results/adaptive_metrics.md`](../results/adaptive_metrics.md)

## 1. Parametrelere göre doğrusal regresyon modeli

İP1'deki hareket denklemleri bilinmeyen parametrelere göre **doğrusaldır**. Bu, en küçük kareler yöntemini doğrudan uygulanabilir kılar:

$$
\underbrace{a_{11}}_{M+m_w+J_w/r^2}\ddot x + \underbrace{Ml}_{}\,(\cos\theta\,\ddot\theta - \sin\theta\,\dot\theta^2) + b_m\frac{\omega}{r} + b_r\dot x + c_r\,\mathrm{sgn}(\dot x) + d_x = \frac{\tau}{r}
$$
$$
Ml\,(\cos\theta\,\ddot x - g\sin\theta) + \underbrace{a_{22}}_{Ml^2+J_b}\ddot\theta - b_m\,\omega = -\tau,\qquad \omega = \dot x/r - \dot\theta
$$

$\vartheta = [a_{11},\ Ml,\ a_{22},\ b_m,\ b_r,\ c_r,\ d_x]$. Burada $d_x = (M+m_w)g\sin\alpha - F_{dış}$ eğim ve sabit dış kuvvetleri temsil eden bir bozucu terimdir. Teker kütlesi, ataleti ve yarıçapı bilinen kabul edildiğinden $M$, $l$ ve $J_b$ kestirimden tek şekilde geri hesaplanabilir.

**İvmeler türev alınmadan hesaplanır.** Gürültülü sayısal türev yerine her iki tarafa aynı ikinci derece alçak geçiren filtre uygulanır (*state-variable filter*, $F(s) = \omega_f^2/(s+\omega_f)^2$, $\omega_f = 2\pi\cdot 4$ Hz). Filtre doğrusal olduğu için $\vartheta$ sabitken $F(y) = F(\varphi)^T\vartheta$ ilişkisi korunur. Filtrelenmiş ivme, filtrenin iç durumundan doğrudan okunur [14].

## 2. RLS ve güvenlik mekanizmaları

Temel güncelleme, unutma faktörlü RLS'dir ($\lambda = 0.995$, ≈ 1 s bellek):

$$K = \frac{P\varphi}{\lambda + \varphi^TP\varphi},\quad \hat\vartheta \leftarrow \hat\vartheta + K(y - \varphi^T\hat\vartheta),\quad P \leftarrow (P - K\varphi^TP)/\lambda$$

Kapalı döngüde naif bir RLS'nin başarısız olduğu durumlar deneylerle belirlendi ve her biri için bir önlem eklendi:

| Sorun (deneyde görülen) | Önlem |
|---|---|
| %50 belirsizlikli başlangıç kovaryansıyla 3–5 katlık değişimlere yakınsamıyor | Zayıf ön bilgi: $P_0$ = (10 × nominal)²; kovaryans üst sınırı (zayıf uyarımda *wind-up*'ı önler) |
| Fiziksel olmayan değerler | Parametre izdüşümü (fiziksel aralıklar) [16] |
| Tork doygunluğunda komut ≠ uygulanan tork → yanlı veri | Ölü bölge: doygunluk veya \|θ\| > 23° iken güncelleme yok |
| İtme (modelde olmayan kuvvet) kestirimi bozuyor | Aykırı değer reddi: öngörü hatası > 4σ ise örnek atılır |
| Aykırı değer reddi yük değişimini de reddediyor → robot düşüyor | **Kalıcılık testi:** olaydan 0.5 s sonra hata hâlâ büyükse değişim kalıcı kabul edilir, kovaryans sıfırlanır ve bekleme süresindeki tamponlanmış veri yeniden işlenir |
| Gürültülü verilerle yanlı ama "küçük artıklı" kestirimler | Fiziksel makullük kapısı (M, l, J_b nominalin makul katları içinde) |

Kalıcılık testi, adaptif kontrolün klasik ikilemine bir çözüm getiriyor: geçici bir bozucu (itme) ile kalıcı bir parametre değişimi (yük) anlık olarak ayırt edilemez. Ayırt edici özellik süredir.

## 3. Adaptif LQR (dolaylı, kesinlik eşdeğerliği)

Her 0.2 s'de kestirilen modelle yeniden doğrusallaştırma ve ayrık Riccati çözümü yapılır (yeni LQI kazancı, ~1 ms). Kazanç değişimi adım başına %50 ile sınırlıdır. Kestirilen Coulomb sürtünmesi ve $d_x$ ileri besleme olarak eklenir:
$\tau_{ss} = (b_m/r + b_r r)v + r(\hat c_r\,\mathrm{sgn}\,v + \hat d_x)$.

İki adaptasyon politikası var:
- **Sürekli (varsayılan):** Kapılar izin verdiği sürece kazanç güncellenir.
- **Olay tetiklemeli (temkinli):** Yalnızca kalıcı bir değişim algılandıktan sonra güncellenir. Entegre sistemde (gerçekçi algılama) bu kullanılır.

## 4. Sonuçlar (ideal algılama: gecikmesiz, gürültüsüz durum)

| Deney | Sabit LQI | Adaptif LQR | RLS kestirimi |
|---|---|---|---|
| D4: +1 kg, 0.30 m yükseklikte | **düştü** (t = 3.1 s) | ayakta, θ maks 4.7°, enerji 0.53 J | M̂ = 2.17 kg (gerçek 2.20), l̂ = 19.5 cm (20.2) |
| D5: 6° yokuş + Coulomb 0.3 N | ayakta, konum RMS 1.9 cm | ayakta, 1.9 cm | d̂_x = 1.41 N (gerçek 1.33), ĉ_r = 0.13 N (0.30) |
| D3: 5 N itme | ayakta | ayakta, aynı performans | itme reddedildi, M̂ = 1.208 kg (1.200) |

![adaptif D4](../results/adaptif_D4.png)

**Yük taraması** (0.30 m yükseklik, [`results/sweep_payload_adaptive.png`](../results/sweep_payload_adaptive.png)): Sabit LQI 1.0 kg'da düşüyor. Adaptif LQR 1.0 kg'ı ve 1.5 kg'ı kurtarıyor; 1.25 kg'da ve 1.75 kg'dan itibaren düşüyor. Sonucun tek düze olmaması, adaptasyonun yük değişiminden hemen sonraki geçici rejimde kırılgan olduğunu gösteriyor. Bu evrede RLS kestirimi kısa süre yanlış yöne sapabiliyor (örneğin M̂ ≈ 0.72 kg). Makullük kapısı bu yanlış kestirimi kazanca dönüştürmüyor, ama o sırada kontrolcü nominal kazançlarla kalıyor.

## 5. Başarısızlık koşulları

### 5.1 Adaptasyon hızı ile kararsızlık hızı arasındaki yarış
Robot dururken (θ ≈ 0, ivme yok) yük değişimi regresörlerde görünmez, yani **gözlemlenemez**. Değişim ancak hareket başlayınca fark edilir; bekleme süresi ve kalıcılık testi de buna ~0.5 s ekler. Kesin kütle eşiği politikaya göre değişiyor: sürekli modda 1.25 kg, temkinli modda 1.0 kg bile düşüyor. Ortak nokta şu: 1 kg yükte değişim hareket başladıktan ~0.65 s sonra (t ≈ 2.66 s) doğrulanıyor, sabit LQI ise ~1.1 s sonra (t ≈ 3.1 s) düşüyor. Yük ağırlaştıkça düşme süresi kısalıyor; bu süre doğrulama süresinin altına inince adaptasyon yetişemiyor. Uyarım olmadan öğrenme olmaz (*persistent excitation*).

### 5.2 Regresör gürültüsü: errors-in-variables yanlılığı
| Durum bilgisi | M̂ | l̂ | (gerçek: 1.20 kg, 12 cm) |
|---|---|---|---|
| Gürültüsüz | 1.208 kg | 11.94 cm | |
| Gürültü ×0.5 | 0.510 kg | 5.13 cm | |
| Gürültü ×1 (θ σ = 0.5°) | 0.463 kg | 5.60 cm | |
| KF-tilt+GT kestirimleri (sensör zinciri, D2) | 0.95–0.97 kg | 1.8–3.0 cm | |

En küçük kareler, regresörlerin hatasız olduğunu varsayar. θ kestirimindeki hata $g\sin\theta$ terimiyle $Ml$'yi çarpar ve kestirimi sıfıra doğru çeker (*attenuation bias*, [14]). Daha hassas KF+GT kestirimiyle (θ hatası 0.47°) bu yanlılığın belirgin şekilde azalması, mekanizmanın doğru belirlendiğini destekliyor. Tehlikeli olan şu: bu durumda artık hata küçük kalıyor (0.002 N·m), dolayısıyla kalite ölçüsü yanlılığı **fark etmiyor**. Makullük kapısının eklenme nedeni budur.

Bunun sonucunda, gerçekçi algılamalı entegre sistemde adaptif kontrolcü temkinli modda çalışıyor. Gerçek robot tesisinde LQI ile aynı sonuçları veriyor; yani zarar vermiyor ama fayda da sağlamıyor (İP7). İdeal olmayan (gürültülü) ölçümle D6'da adaptif kontrolcü enerjiyi 8.3 J'den 2.3 J'ye düşürüyor. Bu bir tasarım başarısı **değil**: yanlı kestirim kazançları rastlantısal olarak yumuşatmış ve gecikme kaynaklı salınım azalmış.

### 5.3 Ayırt edilemeyen parametreler
$b_m/r^2$ ve $b_r$ aynı regresöre ($\dot x$) bağlı; sabit hızda $b_r$ ile $c_r$ de birbirinden ayrılamıyor (D5: ĉ_r = 0.13, b̂_r = 0.067). Bu parametrelerin yalnızca bileşimleri tanılanabiliyor.

## 6. Çözüm önerileri (gelecek çalışma)
- Yanlılığa karşı **instrumental variables** yöntemi veya tanılamanın ham sensör sinyallerinden yapılması (model tabanlı kestirimle döngüsel bağımlılığın kırılması)
- Değişim algılandığında küçük, bilinçli bir uyarım sinyali (*probing*) eklemek
- Tanılama ile kontrol arasında, RLS kovaryansına bağlı ölçeklenen dayanıklı (robust) kazanç tasarımı
