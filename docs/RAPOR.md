# Self-Balancing Robot with System Identification and Digital Twin — Teorik Rapor

**Robot Tasarımı ve Uygulamaları 2026-2027 · Grup G13 · Konu 08 (Dynamic Modeling & Adaptive Control)**

| Üye | Sorumluluk alanı | Rapor bölümü |
|---|---|---|
| Polat Ceylan | Koordinasyon, sistem entegrasyonu, Digital Twin (İP6, İP7) | 7, 8 |
| Ahmet Şahin Yılmaz | Dinamik modelleme, simülasyon ortamı (İP1, İP2) | 2, 3 |
| Yusuf Cihan Yılmaz | Sensör modeli, durum kestirimi (İP3) | 4 |
| Yusuf İslam Çelik | Kontrolcü tasarımı ve karşılaştırması (İP4) | 5 |
| Abdullah Eren Korkmaz | Sistem tanılama, adaptif kontrol (İP5) | 6 |

Özet, başarısızlık analizi (Bölüm 9) ve sonuçlar (Bölüm 10) grubun ortak çalışmasıdır.

---

## Özet

İki tekerli, kendi kendini dengeleyen bir robotun doğrusal olmayan dinamik modeli Lagrange yöntemiyle çıkarıldı. Bu model üzerine sensör modelleri, durum kestirimcileri (tamamlayıcı filtre, Kalman filtresi, EKF, gecikme telafisi), beş kontrolcü (kaskad PID, LQR, LQI, kısıtlı MPC, RLS tabanlı adaptif LQR) ve bir Digital Twin içeren entegre bir simülasyon kuruldu. Kontrolcüler yalnızca hata açısından değil; kararlılık, bozucu bastırma, model belirsizliği, gecikme toleransı, enerji ve hesaplama maliyeti açısından da altı tekrarlanabilir senaryoda karşılaştırıldı. Nominal modelden bilinçli olarak sapan bir "gerçek robot" tesisi tanımlandı ve Digital Twin'in robot davranışını ne kadar öngörebildiği ölçüldü.

Başlıca bulgular:
1. **Nominal modelde en iyi olan kontrolcü, modellenmemiş etkilere en duyarlı kontrolcü olabiliyor.** LQR 10 ms algılama gecikmesinde kalıcı salınıma giriyor; PID 10 ms'de hâlâ salınımsız, onda salınım 12.5 ms'de başlıyor.
2. **Model tabanlı gecikme telafisi gecikme toleransını büyük ölçüde artırıyor** (20 ms'de salınım 5.3° yerine 0.2°). Ama zamanlama varsayımı yanlışsa ya da motor dinamiği modellenmemişse robot düşüyor (LQG'nin garantili paylarının olmaması).
3. **MPC, LQI'nin düştüğü 18 N'luk itmede açı kısıtı sayesinde ayakta kalıyor.** Bedeli, Python'da kontrol periyoduna (5 ms) yaklaşan çözüm süresi.
4. **RLS, ideal ölçümle kütleyi ve kütle merkezi yüksekliğini %0.4–3.5 hatayla kestiriyor** ve adaptif LQR, sabit LQI'nin düştüğü yükü taşıyabiliyor. Gerçekçi (gürültülü, kestirilmiş) durum bilgisiyle ise errors-in-variables yanlılığı kestirimi ciddi biçimde bozuyor.
5. **Model güncelleme, Digital Twin'in öngörü hatasını parametrik uyumsuzluklarda 16–190 kat azaltıyor; yapısal uyumsuzlukta (motor gecikmesi) azaltmıyor.** Twin, kapalı çevrimde robotun düşüp düşmeyeceğini 30 koşunun 30'unda doğru öngörüyor; kontrolcü sıralamalarındaki uyum ortalama ρ = 0.73.

---

## 1. Giriş ve problem tanımı

İki tekerli ters sarkaç, açık çevrimde kararsız, eksik tahrikli (tek tork girişi, iki serbestlik derecesi) ve minimum faz olmayan bir sistemdir [1, 2]. Robotun hem dengede kalması hem de verilen konum/hız hedeflerine gitmesi gerekir. Yük, sürtünme ve algılama gecikmesi değiştiğinde sabit ayarlı bir kontrolcünün yeterli olmayabileceği bu projenin çıkış noktasıdır.

Projenin temel mühendislik sorusu **kararlılık, hareket kabiliyeti ve enerji tüketimi arasındaki ödünleşimdir.** Bu rapor bu soruyu şu alt sorulara ayırarak ele alır:

| # | Soru | Bölüm |
|---|---|---|
| S1 | Dinamik model ve doğrusallaştırma hangi koşullarda yeterli? | 2, 7 |
| S2 | Gürültülü ve gecikmeli sensörlerden durum nasıl kestirilir; kestirimci kapalı döngüyü nasıl etkiler? | 4 |
| S3 | PID, LQR, MPC ve adaptif kontrol; kararlılık, bozucu bastırma, belirsizlik ve maliyet açısından nasıl karşılaştırılır? | 5 |
| S4 | Parametreler çevrim içi kestirilebilir mi; model güncelleme ne zaman fayda sağlar? | 6, 7 |
| S5 | Digital Twin robotun davranışını öngörmede ve tasarım kararlarını test etmede ne ölçüde kullanılabilir? | 7, 8 |
| S6 | Sistem hangi koşullarda başarısız oluyor ve neden? | 9 |

## 2. Dinamik model (İP1)

Ayrıntı: [01_dinamik_model.md](01_dinamik_model.md)

Genelleştirilmiş koordinatlar $q = [x, \theta]$ (teker konumu, gövde eğimi), durum $s = [x, \theta, \dot x, \dot\theta]$, giriş motor torku $\tau$. Eğim $\alpha$ ve itme $F_d$ dahil hareket denklemleri:

$$
\begin{bmatrix} a_{11} & Ml\cos(\theta+\alpha) \\ Ml\cos(\theta+\alpha) & a_{22}\end{bmatrix}
\begin{bmatrix}\ddot x\\ \ddot\theta\end{bmatrix}
=
\begin{bmatrix} Q_x + Ml\sin(\theta+\alpha)\dot\theta^2 - (M+m_w)g\sin\alpha \\ Q_\theta + Mgl\sin\theta \end{bmatrix}
$$

Model, sürtünmesiz durumda enerjinin korunduğu ($10^{-7}$ bağıl hata) ve $\dot E = \tau\,\omega_{rel}$ güç dengesinin sağlandığı testlerle doğrulandı. Dik denge noktasında açık çevrim kutupları $\{0, -16.6, +12.6, -0.95\}$ rad/s. Gövdenin düşme zaman sabiti yaklaşık 80 ms. Sistem kontrol edilebilir ve minimum faz değil: ileri gitmek için önce geri sürüp öne eğilmek gerekir.

**Varsayımlar ve geçerlilik sınırları:** düzlemsel hareket, kaymasız yuvarlanma, rijit gövde, tork girişli ideal motor (gerçek robot tesisinde 12 ms gecikme var) ve viskoz sürtünme (gerçek robot tesisinde Coulomb sürtünmesi de var). Motor dinamiği, Coulomb sürtünmesi ve doğrusallaştırma varsayımlarının ihlali Bölüm 7 ve 9'da ölçülerek tartışılıyor; kayma ve yaw bu çalışmada modellenmedi.

## 3. Simülasyon ortamı ve deney tasarımı (İP2)

- Tesis: doğrusal olmayan model, RK4, 1 kHz. Kontrol: 200 Hz, ZOH.
- Motor: 0.5 N·m tork sınırı, doğrusal tork–hız eğrisi, isteğe bağlı birinci derece gecikme.
- Sensörler: jiroskop (sapma 0.02 rad/s), ivmeölçer (dinamik ivme dahil), enkoder (1320 sayım/tur), ayarlanabilir gecikme.
- PyBullet yerine kendi simülatörümüzün seçilmesinin gerekçesi: model–gözlem farkının **hangi nedene** bağlı olduğunu kontrollü biçimde belirleyebilmek (ayrıca PyBullet'ın Windows/Python 3.13 paketi yok).

| Senaryo | İçerik | Değişen parametre |
|---|---|---|
| D1 | Başlangıçta 10° eğimden dengelenme | θ₀ |
| D2 | 1 m trapez hız profili takibi | mesafe, v_max |
| D3 | t = 1 s'de gövdeye 5 N × 100 ms itme | itme kuvveti |
| D4 | t = 1 s'de yük ekleme, ardından 0.6 m hareket | yük kütlesi ve yüksekliği |
| D5 | x > 0.3 m'de 6° yokuş + Coulomb sürtünmesi | eğim, c_r |
| D6 | 10 ms algılama gecikmesi + gürültü + itme | gecikme, gürültü |

Metrikler: θ RMS/maks/yerleşme, konum hatası RMS/son/aşım, mekanik enerji $\int|\tau\omega_{rel}|dt$, tork doygunluk oranı, kontrol çağrısı başına hesaplama süresi, kestirim hatası ve Digital Twin öngörü hatası. Tüm deneyler sabit rastgele tohumla tekrarlanabilir (`python simulation/run_all.py`).

## 4. Durum kestirimi (İP3)

Ayrıntı: [03_durum_kestirimi.md](03_durum_kestirimi.md)

İvmeölçer yerçekimiyle birlikte IMU noktasının doğrusal ivmesini de ölçer: $f_x \approx \ddot x + h\ddot\theta - g\theta$. Dengede duran bir robotta tekerler sürekli ivmelendiği için ivmeölçer açısının hatası 2.2° RMS. Bu nedenle iki farklı Kalman filtresi kuruldu:

- **KF-tilt:** ivmeölçer açısını θ ölçümü sayar, dinamik ivmeyi gürültü kabul eder (klasik yaklaşım).
- **KF:** $f_x$'i durum ve torka doğrusal bağlı bir ölçüm olarak modeller ($f_x = Hz + D\tau$).

Her ikisinde de jiroskop sapması ek bir durumdur. Bilinen gecikme için filtre gecikmeli zaman ekseninde güncellenir ve çıkış saklanan torklarla şimdiki zamana taşınır. Bu, Smith öngörücüsünün [13] kestirimciye uygulanmış hâlidir.

| Koşul (LQR) | CF | KF-tilt | KF | KF+GT |
|---|---|---|---|---|
| 0 ms: θ RMSE / salınım | 0.85° / 0.39° | 1.11° / 0.24° | **0.47° / 0.16°** | — |
| 20 ms: θ RMSE / salınım / enerji | 1.91° / 5.3° / 25 J | 2.94° / 7.0° / 30 J | düştü | **0.49° / 0.20° / 0.19 J** |

**Değerlendirme:**
- Dinamik ivmeyi modele katmak θ hatasını yarıya indiriyor.
- EKF bu çalışma bölgesinde (|θ| < 10°) KF'ye göre fayda sağlamıyor ama 10 kat pahalı (300 µs, KF'de 30 µs).
- Gecikme telafisi 20 ms'yi neredeyse gecikmesiz duruma eşdeğer hâle getiriyor.
- Kırılganlık: tam ivmeölçer modelli KF, gecikmeyi bilmezse veya gecikme örnekleme periyodunun katı değilse düşüyor. Modelsiz CF ise ayakta kalıyor. Gerçek robot tesisinde motor gecikmesi tork–ivme ilişkisini bozduğu için bu kestirimci kurgusu düşüyor. Bu, Doyle'un [5] "LQG regülatörlerinin garantili payları yoktur" sonucunun pratik bir örneği.
- Entegre sistem için daha az doğru ama yapısal olarak sağlam olan **KF-tilt + gecikme telafisi** seçildi. Kestirilen gecikme 10 ms varsayılırken gerçek gecikme 0–20 ms arasında değiştiğinde de düşmüyor.

## 5. Kontrol (İP4)

Ayrıntı: [02_kontrol.md](02_kontrol.md). Tüm kontrolcüler yalnızca nominal modelle tasarlandı.

| Kontrolcü | Tasarım | Not |
|---|---|---|
| Kaskad PID | Dış döngü konum/hız → θ_ref (≤ 12°), iç döngü açı | Eşdeğer durum geri beslemesi kısıtlı: $k_v \gtrsim 0.4$'te iç döngü kararsızlaşıyor |
| LQR | Ayrık Riccati, Bryson ağırlıkları, sabit hız ileri beslemesi | Kutuplar −161, −19.5, −1.4 ± 1.2j rad/s |
| LQI | LQR + konum hatası integrali | Sabit bozucularda kalıcı hatasız |
| MPC | N = 20 (100 ms) ufuklu QP, terminal ağırlık = Riccati P; tork sınırı, tork–hız eğrisi, esnek \|θ\| ≤ 20° | Kısıtlar aktif değilken LQI ile aynı (doğrulandı) |
| Adaptif LQR | RLS + periyodik Riccati, ileri besleme (Bölüm 6) | — |

### 5.1 Karşılaştırma (ideal ölçüm)

| Ölçüt | PID | LQR | LQI | MPC | Kaynak |
|---|---|---|---|---|---|
| Dengelenme hızı (D1, θ yerleşme) | **0.28 s** | 0.47 s | 0.47 s | 0.47 s | metrics.md |
| Konum takibi (D2, RMS) | 7.8 cm | 5.7 cm | **3.7 cm** | **3.7 cm** | metrics.md |
| Eğimde kalıcı hata (D5) | 1.3 cm | 6.5 cm | **0.5 cm** | **0.5 cm** | metrics.md |
| Enerji (D1) | 0.19 J | **0.08 J** | 0.12 J | 0.12 J | metrics.md |
| Gecikme toleransı (salınım < 1°) | **≤ 10 ms** | ≤ 7.5 ms | ≤ 7.5 ms | ≤ 7.5 ms | sweep_delay |
| En büyük karşılanan itme (100 ms) | **≥ 20 N** | **≥ 20 N** | 16 N | 18 N | sweep_push |
| 16 N itmede θ maks / konum sapması | 12.8° / 0.62 m | 24.2° / 0.39 m | 37.1° / 0.32 m | 20.1° / 0.40 m | sweep_push |
| Hesaplama (Python, ortalama) | ~10–45 µs | ~10–30 µs | ~15–45 µs | **2.3–5.5 ms** | metrics.md |

### 5.2 Ödünleşimler
- **Kararlılık ↔ hareket kabiliyeti:** PID'nin θ_ref sınırı gövdeyi az eğdirir ama robot büyük itmelerde uzağa sürüklenir (20 N'da ~1 m). LQI konumu sıkı tutar ama agresif eğilir ve tork sınırına çarpıp düşer. MPC, açıyı kısıtla sınırlayıp torku kısıtlar içinde kullanarak iki ucun arasında bir denge kurar.
- **Optimallik ↔ dayanıklılık:** LQR'ın çok hızlı kutbu (−161 rad/s) nominal modelde iyi performans verir ama gecikmede faz payını en önce tüketen kutup budur. Daha yumuşak bir LQR (en hızlı kutup ≈ −30 rad/s) gecikme varsayımı yanlış olduğunda daha az salınım yapıyor.
- **Performans ↔ hesaplama maliyeti:** MPC, LQR'dan yaklaşık 100–250 kat pahalı. Python + CVXPY'de çözüm süresi 5 ms'lik periyoda yaklaşıyor. Gömülü bir sistemde açık (explicit) MPC veya özel bir QP çözücü gerekir.
- **Enerji:** Kalıcı salınım enerjiyi 10–100 kat artırıyor (D6: LQR 8.8 J, PID 1.0 J). Gecikme telafisi bu salınımı ortadan kaldırarak enerjiyi gecikmesiz duruma indiriyor.

## 6. Sistem tanılama ve adaptif kontrol (İP5)

Ayrıntı: [04_sistem_tanilama_adaptif.md](04_sistem_tanilama_adaptif.md)

Hareket denklemleri $\vartheta = [a_{11}, Ml, a_{22}, b_m, b_r, c_r, d_x]$ parametrelerine göre doğrusal olduğu için RLS doğrudan uygulanabiliyor. İvmeler, her iki tarafa aynı alçak geçiren filtre uygulanarak türev almadan elde ediliyor. Kapalı döngüde naif RLS'nin başarısız olduğu durumlar deneylerle belirlendi ve her biri için önlem eklendi: zayıf ön bilgi, kovaryans sınırı, ölü bölge, aykırı değer reddi, kalıcılık testi ile kovaryans sıfırlama, makullük kapısı.

| Sonuç | Değer |
|---|---|
| İdeal ölçümle tanılama (gerçek robot verisi) | M 1.325 (1.32) kg, l 12.95 (13.0) cm, c_r 0.151 (0.15) N |
| Ağır yük (D4, +1 kg @ 0.30 m) | Sabit LQI düşüyor; adaptif LQR ayakta (M̂ = 2.17 kg, gerçek 2.20) |
| İtme ve kalıcı değişim ayrımı | İtme reddediliyor (M̂ = 1.208 kg); yük değişimi ~0.65 s'de algılanıyor |
| Gürültülü durumla tanılama | M̂ = 0.46 kg (gerçek 1.20): errors-in-variables yanlılığı |

**Değerlendirme:** Adaptasyon, değişim gözlemlenebilir (uyarım var) ve veri yanlısız olduğunda çalışıyor. Bu koşullar sağlanmadığında yanlış bir model kazanca dönüşebilir. Bu yüzden güvenlik kapıları ve gerçekçi algılamada temkinli (olay tetiklemeli) politika kullanılıyor. Ödünleşim: temkinli politika zarar vermiyor ama hızlı gelişen değişimlere (1 kg yük) yetişemiyor.

## 7. Digital Twin doğrulaması (İP6)

Ayrıntı: [05_digital_twin.md](05_digital_twin.md)

Twin, nominal parametreli doğrusal olmayan modeldir. Açık çevrimde kararsız bir sistemde serbest simülasyon hatası $e^{\lambda h}$ ile büyüdüğü için birincil ölçü h-adım-ileri öngörü hatasıdır.

| Uyumsuzluk | Nominal twin θ RMSE @100 ms | RLS ile güncellenmiş twin |
|---|---|---|
| Yük +0.4 kg | 0.90° | 0.012° |
| Coulomb 0.3 N | 1.21° | 0.071° |
| Viskoz sürtünme ×2 | 2.07° | 0.011° |
| Motor gecikmesi 15 ms (yapısal) | 0.14° | 0.12° |
| Gerçek robot (karma) | 1.57° | 0.099° |

- **Öngörü ufku:** nominal twin gerçek robotu 25 ms'de 0.1°, 100 ms'de 1.6°, 250 ms'de 16° hatayla öngörüyor.
- **Model güncellemenin faydası:** uyumsuzluk parametrik olduğunda büyük (16–190 kat), yapısal olduğunda yok denecek kadar az. Kalan hatanın kaynağı model yapısındaki eksiklik (motor dinamiği).
- **Doğrusallaştırma:** yaklaşık 10°'ye kadar geçerli (100 ms'de 1.2° fark); 20°'de 6.4°, 30°'de 14.7° fark.
- **Çevrim içi güncelleme (D4):** yük değişimi algılandıktan sonra 100 ms öngörü hatası 1.98°'den 0.09°'ye iniyor. Robot hareketsizken değişim gözlemlenemiyor.

## 8. Entegre sistem: Digital Twin bir tasarım aracı olarak (İP7)

Tam zincir: sensörler (5 ms gecikme; D6'da 10 ms) → KF-tilt + gecikme telafisi → kontrolcü. Beş kontrolcü × altı senaryo önce twin'de (nominal tesis), sonra gerçek robot tesisinde çalıştırıldı ([`results/integrated_metrics.md`](../results/integrated_metrics.md)).

| Soru | Sonuç |
|---|---|
| Twin, düşme/ayakta kalmayı doğru öngörüyor mu? | **30/30** |
| Kontrolcü sıralamaları uyumlu mu? (Spearman ρ, 17 karşılaştırmanın ortalaması) | **0.73** (D6 θ maks'ta twin değerleri eşit olduğu için ρ tanımsız) |
| "En iyi kontrolcü" aynı mı? | 18 durumun 13'ünde |

Twin mutlak metrikleri tam tutturmuyor; örneğin gerçek robottaki fazla sürtünme salınımları sönümlüyor ve D1'de konum hatasını azaltıyor. Twin'in en zayıf olduğu yer de bu: D1'de konum hatası sıralaması ters çıkıyor (ρ = −0.37). Ama kontrolcüler arası **karşılaştırmanın yönünü** büyük ölçüde doğru veriyor. Twin'in tasarım aracı olarak kullanılmasının asıl değeri de budur: mutlak performans tahmini değil, alternatifler arasında güvenilir bir eleme.

Gerçekçi algılamanın görünür bir yan etkisi tork sinyalinde ortaya çıkıyor ([`results/entegre_D3_gercek.png`](../results/entegre_D3_gercek.png)). LQI, MPC ve adaptif kontrolcünün torkunda ±0.1 N·m'lik yüksek frekanslı titreşim var. KF-tilt'in θ/θ̇ kestirimindeki gürültü yüksek LQR kazançlarıyla büyüyor. Bu titreşim konum veya açı metriklerinde pek görünmüyor, ama gerçek bir motorda ısınma, gürültü ve şanzıman aşınması demek. Kazanç yumuşatma veya tork komutuna alçak geçiren filtre eklemek bir sonraki tasarım adımı olmalı.

Temkinli adaptif kontrolcü gerçek robotta tüm senaryolarda LQI ile aynı sonucu veriyor: RLS artığı kalite eşiğinin üstünde kaldığı için hiç adapte olmuyor. Twin'de ise D5'teki eğimi algılayıp adapte oluyor ve konum hatası biraz kötüleşiyor (3.6 → 4.2 cm). Gerçekçi algılamada adaptasyon bu sistemde fayda sağlamıyor.

Çalışan simülasyonun animasyonları: [`results/animasyon_D3_lqi.gif`](../results/animasyon_D3_lqi.gif), [`results/animasyon_D4_adaptif.gif`](../results/animasyon_D4_adaptif.gif).

## 9. Başarısızlık analizi

| # | Koşul | Ne oluyor? | Neden? | Kanıt |
|---|---|---|---|---|
| B1 | Algılama gecikmesi > 7.5–10 ms (telafisiz) | Tork sınırında kalıcı salınım; ≥ 37.5 ms'de PID düşüyor | Gecikme faz payını tüketiyor; hızlı LQR kutbu en duyarlı | sweep_delay.png |
| B2 | Model tabanlı KF, gecikmeyi bilmiyor | Robot düşüyor (CF düşmüyor) | Ölçülen ivme yanlış torka bağlanıyor | estimation_metrics.md |
| B3 | Gecikme varsayımı yarım periyot yanlış / motor gecikmesi var | Tam modelli KF+GT düşüyor | Tork–ivme zamanlaması bozuluyor; LQG garantisizliği [5] | estimation_robustness.md |
| B4 | Büyük itme (≥ 18 N LQI, ≥ 20 N MPC) | Düşme | Tork sınırı; > 10° açılarda doğrusal model geçersiz | sweep_push.png, dt_dogrusallastirma.png |
| B5 | Eğim, sabit kontrolcü integral eylemsiz | 6.5 cm kalıcı konum hatası (LQR) | Modelde olmayan sabit bozucu | D5_karsilastirma.png |
| B6 | Yüksek ve ağır yük (≥ 1 kg @ 0.30 m) | Sabit LQI düşüyor; adaptif ≥ 1.75 kg'da (1.25 kg'da da) düşüyor | Gözlemlenemeyen değişim + doğrulama gecikmesi | sweep_payload_adaptive.png |
| B7 | Gürültülü/kestirilmiş durumla RLS | Kütle ~%60 düşük kestiriliyor | Errors-in-variables yanlılığı | adaptive_metrics.md |
| B8 | Yapısal model eksikliği (motor dinamiği) | Twin güncellemesi hatayı azaltamıyor | Hiçbir parametre değeri eksik durumu açıklayamaz | dt_guncelleme.png |
| B9 | MPC hesaplama süresi | Python'da ~5 ms ≈ kontrol periyodu | QP çözümü; gerçek zamanlı uygulanamaz | metrics.md |
| B10 | Kayma (V2) | Modelde yok | Kaymasız yuvarlanma varsayımı; çekiş sınırı tanımsız | 01_dinamik_model.md |

## 10. Sonuç ve gelecek çalışma

1. Tek bir "en iyi kontrolcü" yok. Seçim önceliğe göre değişiyor: açı güvenliği ve basitlik için PID, enerji için LQR, konum doğruluğu için LQI/MPC, kısıtlı bölgede dayanıklılık için MPC.
2. Gecikme, bu sistemin en kritik modellenmemiş etkisi. Model tabanlı telafi büyük kazanç sağlıyor, ama telafinin dayandığı varsayımlar (zamanlama, motor dinamiği) bozulursa sistem modelsiz bir filtreden daha kırılgan hâle geliyor.
3. Model güncelleme yalnızca parametrik uyumsuzlukları çözüyor; yapısal uyumsuzluklar model yapısının genişletilmesini gerektiriyor.
4. Digital Twin, kısa ufuklu öngörüde ve tasarım alternatiflerini karşılaştırmada güvenilir; mutlak performans tahmininde sistematik fark gösteriyor.

**Gelecek çalışma:** motor dinamiğinin modele ve kestirimciye eklenmesi; instrumental variables veya ham sensör tabanlı tanılama; açık MPC veya gömülü QP; yaw ekseni ve kayma modeli; gerçek bir robot üzerinde doğrulama.

## Kaynaklar

Tam liste: [../references/README.md](../references/README.md). Metindeki numaralar o listeye aittir.
