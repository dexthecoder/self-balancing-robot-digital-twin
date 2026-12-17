# İP2 + İP4 — Simülasyon Ortamı ve Kontrolcülerin Karşılaştırılması (ilk sürüm)

Kod: [`src/sbr/simulator.py`](../src/sbr/simulator.py), [`src/sbr/scenarios.py`](../src/sbr/scenarios.py), [`src/sbr/controllers/`](../src/sbr/controllers/) · Sonuçlar: [`results/`](../results/)

> Bu belge ilk deney turunun sonuçlarını içerir. Durum kestirimi (İP3) henüz eklenmedi. Kontrolcüler gecikmeli ve gürültülü *durum ölçümünü* doğrudan kullanıyor. MPC ve adaptif kontrol sonraki adımlarda eklenecek.

## 1. Simülasyon ortamı (İP2)

| Bileşen | Seçim | Gerekçe |
|---|---|---|
| Tesis modeli | İP1'deki doğrusal olmayan model, RK4, 1 kHz | Kararsız kutup 12.6 rad/s; 1 ms adım bu dinamiğin ~80 katı hızında |
| Kontrol döngüsü | 200 Hz, sıfırıncı derece tutucu (ZOH) | Gömülü mikrodenetleyicide gerçekçi bir frekans |
| Motor | Tork sınırı 0.5 N·m, doğrusal tork–hız eğrisi (ω_max = 40 rad/s), isteğe bağlı birinci derece gecikme | Kontrolcünün nominal modelinde bulunmayan doygunluk etkilerini temsil eder |
| Ölçüm | Ayarlanabilir gecikme (1 ms çözünürlük) + Gauss gürültüsü | D6 senaryosu ve İP3 için altyapı |
| Bozucular | Gövde KM'sine itme kuvveti, konuma bağlı eğim, zamanla değişen yük/sürtünme | D3–D5 senaryoları |

**Neden PyBullet değil?** PyBullet'ın Windows/Python 3.13 için hazır paketi yoktur. Daha önemlisi, kendi modelimizle "gerçek" tesisin hangi bakımdan nominal modelden saptığını (Coulomb sürtünmesi, yük, motor sınırları, gecikme) **bilinçli ve ölçülebilir** biçimde belirleyebiliyoruz. Bu, Digital Twin doğrulamasında (İP6) model–gözlem hatasını belirli nedenlere bağlamak için gereklidir. İstenirse PyBullet daha sonra bağımsız bir "gerçek robot" olarak eklenebilir.

## 2. Kontrolcüler (İP4)

Üç kontrolcü de **yalnızca nominal modelle** tasarlandı. Senaryolardaki tesis değişikliklerinden haberleri yoktur.

### 2.1 Kaskad PID
```
θ_ref = kp_x (x_ref − x) + kv (v_ref − ẋ) + ki_x ∫(x_ref − x) dt      (|θ_ref| ≤ 12°)
τ     = kp_θ (θ − θ_ref) + kd_θ θ̇
```
Kazançlar: kp_θ = 6, kd_θ = 0.4, kp_x = 0.3 rad/m, kv = 0.3 rad/(m/s), ki_x = 0.1.

Ayar yöntemi: önce iç (açı) döngüsü tek başına ayarlandı. Ardından dış döngü yaklaşık 30 kat daha yavaş seçildi ve kapalı çevrim kutupları ayrık doğrusal modelde kontrol edildi:

- İç döngü: −44 ± 36j rad/s (ζ ≈ 0.78)
- Dış döngü: −1.2 ± 1.0j rad/s ve integral kutbu

**Önemli bulgu:** Kaskad yapı aslında kısıtlı bir durum geri beslemesidir, $K_{eff} = [k_{p\theta}k_{px},\ k_{p\theta},\ k_{p\theta}k_v,\ k_{d\theta}]$. Hız kazancı $k_v$ ve açı kazancı $k_{p\theta}$ çarpım hâlinde etkilediği için $k_v \gtrsim 0.4$ olduğunda **iç döngü kararsızlaşır** (`test_pid_large_velocity_gain_destabilizes_inner_loop`). PID'de kazançlar birbirinden bağımsız seçilemez. LQR'ın sistematik tasarımı bu sorunu ortadan kaldırır.

### 2.2 Ayrık zamanlı LQR
Model ZOH ile 5 ms'de ayrıklaştırıldı. Ağırlıklar Bryson kuralıyla seçildi: izin verilen maksimum sapmalar x 0.10 m, θ 0.05 rad, ẋ 0.5 m/s, θ̇ 1 rad/s, τ 0.3 N·m.

$$K_{LQR} = [-1.92,\ -5.22,\ -1.70,\ -0.47],\qquad \text{kutuplar: } -161,\ -19.5,\ -1.41 \pm 1.23j \text{ rad/s}$$

Takip için sabit hız trim değerleri ileri besleme olarak eklenir: $\tau = \tau_{ss}(v_{ref}) - K(s - s_{ref})$.

### 2.3 LQI (integral eylemli LQR)
Konum hatasının integrali ek bir durum olarak eklendi ($\int x$ için izin verilen sapma 0.05 m·s). Eğim ve Coulomb sürtünmesi gibi sabit bozucularda kalıcı hatayı giderir.

## 3. Deney sonuçları

Tam tablo: [`results/metrics.md`](../results/metrics.md). Grafikler: `results/D*_karsilastirma.png`, `results/sweep_*.png`.

| Senaryo | Gözlem |
|---|---|
| **D1** 10° başlangıç eğimi | Üçü de toparlanıyor. PID açıyı daha hızlı oturtuyor (0.28 s, LQR 0.47 s) ama 1 cm konum hatası bırakıyor. En az enerjiyi LQR harcıyor (0.08 J, PID 0.19 J). |
| **D2** 1 m trapez profil | Konum RMS hatası: LQI 3.7 cm < LQR 5.7 cm < PID 7.8 cm. Hedefi aşma: PID 16 cm, LQR 11 cm, LQI 8 cm. Aşımın nedeni ivme ileri beslemesinin olmaması: robot hızlanma evresinde önce eğilmek zorunda olduğu için referansın gerisinde kalıyor (minimum faz olmayan davranış). |
| **D3** 5 N × 100 ms itme | Benzer en büyük eğim (PID 7.4°, LQR 7.6°). LQI integratörü nedeniyle daha fazla eğiliyor (11.5°). |
| **D4** +0.4 kg yük (0.25 m) | Yükseğe eklenen yük üç kontrolcüyü de bozmuyor. Kütle merkezi yükseldiği için düşme dinamiği yavaşlıyor. Yük taraması 1.6 kg'a kadar düşme göstermiyor. |
| **D5** 6° yokuş + Coulomb sürtünmesi | **LQR 6.5 cm kalıcı konum hatası bırakıyor.** İntegral içeren PID (1.3 cm) ve LQI (0.5 cm) bu hatayı gideriyor. Modelde olmayan sabit bozucular için integral eylem şart. |
| **D6** 10 ms gecikme + gürültü | PID sorunsuz. **LQR ve LQI tork sınırında kalıcı salınıma giriyor** (%20 doygunluk, PID'nin ~9 katı enerji). |

### 3.1 Başarısızlık koşulları (parametre taramaları)

**Gecikme** (`sweep_delay.png`, 8 s'lik gürültüsüz koşunun son 1.5 s'sinde θ tepe-tepe genliği): Üç kontrolcü de 7.5 ms'ye kadar 0.1°'nin altında kalıyor. LQR/LQI 10 ms'de, PID ise 12.5 ms'de bu sınırı aşıyor ve tork sınırında kalıcı salınım başlıyor. PID 37.5 ms'de düşüyor. LQR/LQI düşmüyor ama 20°'yi aşan salınımlarla fiilen kullanılamaz hâle geliyor. Neden: LQR'ın −161 rad/s'lik çok hızlı kutbu küçük gecikmelerde faz payını tüketiyor. Bu, *nominal modelde en iyi (optimal) olan kontrolcünün modellenmemiş gecikmeye en duyarlı kontrolcü olabileceğini* gösteriyor. Olası iyileştirmeler: R ağırlığını artırmak (daha yumuşak LQR), model tabanlı gecikme telafisi (öngörücü) ve İP3'teki Kalman filtresi.

**İtme** (`sweep_push.png`): Belirgin bir **kararlılık – hareket kabiliyeti ödünleşimi** ortaya çıkıyor:

| İtme | PID: θ maks / konum sapması | LQR | LQI |
|---|---|---|---|
| 10 N | 12.3° / 0.27 m | 15.3° / 0.24 m | 22.8° / 0.18 m |
| 16 N | 12.8° / 0.62 m | 24.2° / 0.39 m | 37.1° / 0.32 m |
| 20 N | 13.0° / 1.02 m | 30.5° / 0.63 m | **düştü** (18 N'da) |

PID'deki θ_ref sınırı (12°) gövdenin aşırı eğilmesini engelliyor; robot bunun yerine uzağa sürükleniyor. LQI ise konumu sıkı tutmak için agresif biçimde eğiliyor ve 18 N'da tork sınırını aşıp düşüyor. "En iyi kontrolcü" sorusunun cevabı, öncelik açı güvenliği mi yoksa konum mu olduğuna bağlıdır.

### 3.2 Hesaplama maliyeti
Python'da kontrol çağrısı başına ortalama süre PID ≈ 11 µs, LQR ≈ 10 µs, LQI ≈ 15 µs. Üçü de 5 ms'lik periyodun çok altında. MPC eklendiğinde bu karşılaştırma anlam kazanacak.

## 4. Açık sorunlar ve sonraki adımlar
- [ ] **İP3:** IMU (jiroskop + ivmeölçer) ve enkoder ölçüm modeli. Complementary filtre ve Kalman filtresi ile ölçüm gecikmesi ve gürültüsüne karşı karşılaştırma.
- [ ] **İP4:** MPC (CVXPY veya hızlı QP). Tork ve açı kısıtlarını doğrudan ele alması bekleniyor (itme taramasında LQI'nin düştüğü bölge).
- [ ] D2'deki aşımı azaltmak için ivme ileri beslemesi veya referans şekillendirme
- [ ] Gecikmeye dayanıklı LQR ayarı (R taraması) — performans/dayanıklılık ödünleşimi
- [ ] **İP5:** RLS ile kütle, l ve sürtünme kestirimi, adaptif kazanç güncelleme
