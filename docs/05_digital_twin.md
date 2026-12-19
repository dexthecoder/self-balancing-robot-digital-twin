# İP6 — Digital Twin Doğrulaması

Kod: [`src/sbr/digital_twin.py`](../src/sbr/digital_twin.py) · Deney: [`simulation/run_digital_twin.py`](../simulation/run_digital_twin.py), [`simulation/run_integrated.py`](../simulation/run_integrated.py) · Sonuçlar: [`results/dt_metrics.md`](../results/dt_metrics.md), [`results/integrated_metrics.md`](../results/integrated_metrics.md)

## 1. Bu projede Digital Twin ne demek?

Digital Twin, fiziksel bir sistemin onunla eş zamanlı çalışan, ondan veri alan ve gerektiğinde güncellenen sanal modelidir (Grieves ve Vickers [17], Tao vd. [18]). Bu projede iki taraf şöyle tanımlandı:

| Taraf | Ne? | Neyi bilir? |
|---|---|---|
| **Fiziksel robot** | `params.REAL_ROBOT` tesisi: +%10 kütle, +1 cm KM, +%20 atalet, %50/%40 fazla sürtünme, 0.15 N Coulomb sürtünmesi, 12 ms motor gecikmesi | — (gözlenen davranış) |
| **Digital Twin** | İP1'deki doğrusal olmayan model + nominal parametreler (`DigitalTwin`) | Yalnızca nominal model ve robotun komut/ölçümleri |
| **Güncelleme** | RLS (İP5) ile tanılanan parametreler twin'e aktarılır | Robotun çevrim içi verisi |

Gerçek bir robot yerine kontrollü bir "gerçek robot" tesisi kullanmanın avantajı, model–gözlem hatasının **hangi nedene** bağlı olduğunun bilinebilmesi. Her modellenmemiş etki ayrı ayrı açılıp kapatılabiliyor.

## 2. Hata kavramları

Kararsız bir sistemde (açık çevrim kutbu +12.6 rad/s) twin'i robotun komutlarıyla uzun süre serbest çalıştırmak anlamlı değildir: başlangıçtaki en küçük fark $e^{\lambda h}$ ile büyür. Bu yüzden iki ölçü kullanıldı:

1. **h-adım-ileri öngörü hatası (açık çevrim).** Her $t_k$ anında twin gözlenen durumdan başlatılır ve kayıtlı komut torklarıyla $h$ saniye ileri çalıştırılır:
   $$e_h(t_k) = \hat\theta(t_k + h \mid t_k) - \theta(t_k + h),\qquad \mathrm{RMSE}(h) = \sqrt{\overline{e_h^2}}$$
   **Uyum (fit) yüzdesi:** $100\,(1 - \lVert e\rVert / \lVert y - \bar y\rVert)$. 100 mükemmel uyum demektir; 0, "ortalamayı tahmin etmek kadar iyi" demektir; negatif değer ortalamadan daha kötü demektir.
2. **Kapalı çevrim öngörüsü (tasarım aracı).** Twin aynı kontrolcü, kestirimci ve senaryo ile çalıştırılır. Öngördüğü performans metrikleri, robotun gerçekleşen metrikleriyle karşılaştırılır (İP7).

## 3. Sonuçlar

### S1 — Twin hangi ufukta ne kadar doğru?
Nominal twin, gerçek robot için ([`results/dt_ufuk.png`](../results/dt_ufuk.png)):

| Ufuk | 5 ms | 25 ms | 50 ms | 100 ms | 250 ms |
|---|---|---|---|---|---|
| θ RMSE [°] | 0.004 | 0.095 | 0.377 | 1.57 | 16.0 |

Hata, ufukla yaklaşık $e^{\lambda h}$ hızında büyüyor. Twin 25–50 ms ufkunda iyi bir öngörücü; ama nominal hâliyle 100 ms'nin ötesinde güvenilmez (uyum %31).

### S2 — Hangi modellenmemiş etki twin'i ne kadar bozuyor? S3 — Model güncelleme ne zaman fayda sağlıyor?

![model güncelleme](../results/dt_guncelleme.png)

| Uyumsuzluk | Türü | Nominal twin θ RMSE @100 ms | RLS ile güncellenmiş twin | İyileşme |
|---|---|---|---|---|
| Yük +0.4 kg | parametrik | 0.903° | 0.012° | ×75 |
| Coulomb 0.3 N | parametrik (doğrusal olmayan) | 1.209° | 0.071° | ×17 |
| Viskoz sürtünme ×2 | parametrik | 2.073° | 0.011° | ×190 |
| Motor gecikmesi 15 ms | **yapısal** | 0.137° | 0.118° | ×1.2 |
| Gerçek robot (hepsi) | karma | 1.572° | 0.099° | ×16 |

**Model güncelleme, uyumsuzluk modelin parametrelerinde olduğunda büyük fayda sağlıyor. Model yapısında olduğunda sağlamıyor.** Motor gecikmesi modelde bir durum olarak bulunmadığından hiçbir parametre değeri onu açıklayamıyor. Gerçek robotta güncellemeden sonra kalan 0.1°'lik hatanın büyük kısmı da bu yapısal etkiden geliyor. Bu tür hataları azaltmanın yolu model yapısını genişletmek (motor dinamiği durumu eklemek), daha çok parametre kestirmek değil.

Tanılanan parametreler gerçek değerlere çok yakın. Gerçek robot için: M = 1.325 kg (gerçek 1.32), l = 12.95 cm (13.0), b_m = 2.95·10⁻³ (3.0·10⁻³), c_r = 0.151 N (0.15). İstisna b_r (0.050, gerçek 0.07): $b_m/r^2$ ile $b_r$ aynı regresöre ($\dot x$) bağlandığı için bu ikisi ayrı ayrı iyi ayırt edilemiyor, yalnızca bileşimleri kestirilebiliyor.

### S4 — Doğrusallaştırılmış model hangi açıdan sonra yetersiz?
Sıfır tork altında 100 ms sonraki açı farkı (doğrusal − doğrusal olmayan; [`results/dt_dogrusallastirma.png`](../results/dt_dogrusallastirma.png)):

| θ₀ | 5° | 10° | 15° | 20° | 30° | 45° |
|---|---|---|---|---|---|---|
| Fark | 0.17° | 1.19° | 3.32° | 6.44° | 14.7° | 29.6° |

Doğrusal model yaklaşık **10°'ye kadar** yeterli. Bunun ötesinde LQR/MPC'nin tasarım modeli gerçeği temsil etmiyor. Bu, büyük itmelerde (D3, 16 N üstü) LQR/LQI'nin neden başarısız olduğunu da açıklıyor. Twin ve kestirimcide doğrusal olmayan model kullanılmasının gerekçesi de budur.

### S5 — Çevrim içi güncelleme
D4'te 0.30 m yüksekliğe 1 kg yük eklendiğinde ([`results/dt_cevrimici.png`](../results/dt_cevrimici.png)), RLS değişimi hareket başladıktan sonra algılıyor (t ≈ 2.7 s). Bundan sonra güncellenen twin'in 100 ms öngörü hatası 1.98°'den **0.09°'ye** iniyor. Robot dururken (θ ≈ 0, ivme yok) yük değişimi verilerde görünmüyor, yani gözlemlenebilir değil. Twin'in güncellenebilmesi için **uyarım (excitation)** gerekiyor.

### İP7 — Twin bir tasarım aracı olarak işe yarıyor mu?
Beş kontrolcü × altı senaryo tam zincirle (sensörler + KF + kontrolcü) önce twin'de, sonra gerçek robotta çalıştırıldı ([`results/integrated_metrics.md`](../results/integrated_metrics.md)):

- **Düşme/ayakta kalma öngörüsü: 30/30 doğru.**
- Kontrolcü sıralamalarının uyumu (Spearman ρ, konum hatası / θ maks / enerji): ortalama **ρ = 0.73**. D1'deki konum hatası sıralaması ters (ρ = −0.37). D6'da θ maks için ρ tanımsız, çünkü twin'de tüm kontrolcülerin değeri başlangıç eğimine (5°) eşit.
- "En iyi kontrolcü" 18 durumun 13'ünde aynı. Farklı olan beş durumun ikisi, metrikleri birbirine çok yakın LQI ve MPC arasındaki yer değişimi.
- Twin mutlak değerleri tam tutturmuyor. Örneğin gerçek robottaki fazla sürtünme D1'deki konum sapmasını azaltıyor; twin bunu bilmediği için daha kötümser. Ama **kararların yönünü** büyük ölçüde doğru veriyor.

## 4. Değerlendirme

| Soru | Cevap |
|---|---|
| Twin davranışı öngörebiliyor mu? | Kısa ufukta (≤ 50 ms) evet. Uzun ufukta, sistem kararsız olduğu için yalnızca kapalı çevrimde |
| Model güncelleme ne zaman fayda sağlar? | Uyumsuzluk parametrik olduğunda (×16–190). Yapısal olduğunda (motor gecikmesi) sağlamaz |
| Güncelleme için ne gerekir? | Uyarım (hareket), yanlısız durum bilgisi (bkz. İP5'teki errors-in-variables bulgusu) ve aykırı değer yönetimi |
| Twin tasarım kararlarını doğru verir mi? | Düşme öngörüsünde tam (30/30), sıralamada çoğunlukla (ρ = 0.73). Mutlak metriklerde sistematik fark var |
| Model nerede yetersiz? | > 10° açılarda doğrusal model; motor dinamiği; kayma (modelde yok, V2 varsayımı) |
