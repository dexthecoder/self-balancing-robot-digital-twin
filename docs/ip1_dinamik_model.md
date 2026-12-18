# İP1 — Dinamik Modelleme

> İki tekerli ters sarkaç (wheeled inverted pendulum, WIP) robotun doğrusal olmayan
> hareket denklemleri, durum-uzay gösterimi ve denge noktaları etrafında doğrusallaştırma.

| | |
|---|---|
| Kod | [`src/sbr/model/`](../src/sbr/model/) |
| Sembolik türetme | [`derivation.py`](../src/sbr/model/derivation.py) (SymPy) |
| Sayısal model | [`dynamics.py`](../src/sbr/model/dynamics.py) |
| Doğrusallaştırma | [`linearize.py`](../src/sbr/model/linearize.py) |
| Parametreler | [`params.py`](../src/sbr/model/params.py) |
| Analiz betiği | [`simulation/ip1_analysis.py`](../simulation/ip1_analysis.py) |
| Testler | [`tests/test_model.py`](../tests/test_model.py) |
| Çıktılar | [`results/ip1/`](../results/ip1/) |

---

## 1. Sistem ve varsayımlar

Robot; rijit bir gövde, ortak bir aks üzerindeki iki teker ve gövdeye bağlı iki redüktörlü
DC motordan oluşur. Motorlar torku **gövde ile teker arasında** uygular; dolayısıyla tekeri
ileri döndüren tork, gövdeyi geriye yatırır. Bu, sistemi eksik tahrikli (underactuated) yapar:
3 serbestlik derecesi (ilerleme, yunuslama, sapma) yalnızca 2 girdiyle kontrol edilir.

**Varsayımlar** (her birinin geçersiz kaldığı koşul §8'de tartışılmıştır):

1. Tekerler zeminle tek noktada temas eder ve **kaymadan yuvarlanır** (holonomik olmayan kısıt).
2. Gövde ve tekerler rijittir; yuvarlanma (roll) ekseninde dönme yoktur, iki teker de zemindedir.
3. Zemin, eğimi α olan bir düzlemdir (eğimin düşme hattı dünya +X yönündedir).
4. Motor elektriksel zaman sabiti (L/R ≈ 1 ms) mekanik dinamiğe göre ihmal edilir; motor tork kaynağıdır.
5. Dişli boşluğu (backlash) ve esneklik yoktur; dişli sürtünmesi viskoz kabul edilir.
6. Yuvarlanma direnci Coulomb tipindedir ve `tanh(v/v_ε)` ile yumuşatılır.

## 2. Koordinatlar ve parametreler

Eğim düzlemine bağlı P çerçevesi: $x_P$ yokuş yukarı, $z_P$ düzlem normali.

| Sembol | Anlamı | Varsayılan |
|---|---|---|
| $s$ | tekerlerin kat ettiği yol (ileri +) | — |
| $\theta$ | gövde eğimi, **zemin normalinden** ölçülür (öne +) | — |
| $\psi$ | sapma açısı ($\psi=0$: +X, yokuş yukarı) | — |
| $X, Y$ | aks merkezinin düzlemdeki konumu | — |
| $m_b$ | gövde kütlesi | 1.20 kg |
| $l$ | aks → gövde kütle merkezi mesafesi | 0.10 m |
| $I_{bx}, I_{by}, I_{bz}$ | gövde atalet momentleri (KM'ye göre; roll, pitch, yaw) | 8.32, 6.40, 3.20 ×10⁻³ kg·m² |
| $m_w$ | teker kütlesi (her biri) | 0.15 kg |
| $r$ | teker yarıçapı | 0.04 m |
| $I_{wa}, I_{wd}$ | teker ataleti (dönme ekseni, çap ekseni) | 1.2×10⁻⁴, 6×10⁻⁵ kg·m² |
| $d$ | iz genişliği | 0.18 m |
| $J_r = n^2 J_m$ | tekere indirgenmiş rotor ataleti | 4.5×10⁻⁴ kg·m² |
| $b_m$ | dişli/yatak viskoz sürtünmesi | 10⁻³ N·m·s/rad |
| $M = m_b + 2m_w$ | toplam kütle | 1.50 kg |

Gövde 24×16×8 cm dikdörtgen prizma, teker ince disk kabul edilerek atalet değerleri
`RobotParams.from_geometry()` ile hesaplanır. Rotor ataletinin tekere indirgenmiş değeri
($J_r$, dişli oranı 30) teker ataletinin ~4 katıdır — ihmal edilemez.

Genelleştirilmiş hızlar $\nu = (\dot s, \dot\theta, \dot\psi)$, girdiler $u = (\tau_R, \tau_L)$.

## 3. Kinematik

Birim vektörler: $\mathbf e_h = (\cos\psi, \sin\psi, 0)$ (ileri), $\mathbf e_l = (-\sin\psi, \cos\psi, 0)$ (sol), $\mathbf e_z$.

- Aks merkezi: $\mathbf p = (X, Y, r)$, kısıt: $\dot X = \dot s\cos\psi,\ \dot Y = \dot s\sin\psi$
- Gövde KM'si: $\mathbf p_b = \mathbf p + l\sin\theta\,\mathbf e_h + l\cos\theta\,\mathbf e_z$

$$\mathbf v_b = (\dot s + l\cos\theta\,\dot\theta)\,\mathbf e_h + l\sin\theta\,\dot\psi\,\mathbf e_l - l\sin\theta\,\dot\theta\,\mathbf e_z$$

- Teker açıları (kaymadan yuvarlanma): $\dot\varphi_{R,L} = (\dot s \pm \tfrac d2\dot\psi)/r$
- Gövde açısal hızı (gövde çerçevesinde): $\boldsymbol\omega_b = (-\dot\psi\sin\theta,\ \dot\theta,\ \dot\psi\cos\theta)$

## 4. Enerjiler

$$T = \tfrac12 m_b\lVert\mathbf v_b\rVert^2 + \tfrac12\big(I_{bx}\dot\psi^2\sin^2\theta + I_{by}\dot\theta^2 + I_{bz}\dot\psi^2\cos^2\theta\big)
+ \sum_{i\in\{R,L\}}\Big[\tfrac12 m_w v_i^2 + \tfrac12 I_{wa}\dot\varphi_i^2 + \tfrac12 J_r(\dot\varphi_i-\dot\theta)^2\Big] + I_{wd}\dot\psi^2$$

$$V = g\sin\alpha\,\big(M X + m_b l\sin\theta\cos\psi\big) + g\cos\alpha\; m_b l\cos\theta$$

## 5. Genelleştirilmiş kuvvetler (virtüel iş)

Motor $i$ gövde–teker arasında $\tau_i$ uygular; gücü $\tau_i(\dot\varphi_i - \dot\theta)$'dır.
Gövdeye $h_d$ yüksekliğinde ileri yönde $F_d$ itmesi, ayrıca doğrudan $\tau_{d\theta}, \tau_{d\psi}$ bozucu torkları:

$$Q_s = \frac{\tau_R+\tau_L}{r} + F_d,\qquad Q_\theta = -(\tau_R+\tau_L) + F_d h_d\cos\theta + \tau_{d\theta},\qquad Q_\psi = \frac{d}{2r}(\tau_R-\tau_L) + \tau_{d\psi}$$

Sürtünme: motor torku yerine $\tau_i - b_m(\dot\varphi_i-\dot\theta)$ kullanılır; temas noktasında
$F_i = c_{rr}N_i\tanh(v_i/v_\varepsilon) + b_g v_i/r^2$ kuvveti $Q_s \mathrel{-}= F_R+F_L$,
$Q_\psi \mathrel{-}= \tfrac d2(F_R-F_L)$ olarak eklenir.

## 6. Neden düz Lagrange değil? — Lagrange–d'Alembert

Kaymadan yuvarlanma kısıtı $\dot X = \dot s\cos\psi$ **integre edilemez** (holonomik değildir).
Kısıtı kinetik enerjiye önceden yerleştirip $(s,\theta,\psi)$ için Lagrange denklemlerini yazmak
yanlış sonuç verir: $T$, $s$'ye bağlı olmadığından ileri denklemdeki merkezcil
$m_b l\sin\theta\,\dot\psi^2$ terimi ve sapma denklemindeki $m_b l\sin\theta\,\dot s\dot\psi$
Coriolis terimi kaybolur.

Doğru yöntem ([`derivation.py`](../src/sbr/model/derivation.py)):

1. Tam koordinatlar $q = (X, Y, \psi, \theta, \varphi_R, \varphi_L)$ ile $L = T - V$ yazılır.
2. $E(q,\dot q,\ddot q) = \frac{d}{dt}\frac{\partial L}{\partial \dot q} - \frac{\partial L}{\partial q} - Q$ hesaplanır.
3. Kısıtları sağlayan hızlar $\dot q = S(q)\,\nu$ ve $\ddot q = \dot S\nu + S\dot\nu$ yerleştirilir.
4. Kısıt kuvvetleri $S^\top$ ile izdüşürülerek yok edilir: $S^\top E = 0$.

## 7. Hareket denklemleri

$$M(\theta)\,\dot\nu = h(q,\nu) + Q(\tau, F_d)$$

$K \equiv m_b l^2 + I_{bx} - I_{bz}$ ve $J_w \equiv I_{wa} + J_r$ olmak üzere:

$$M(\theta) = \begin{bmatrix}
M + \dfrac{2J_w}{r^2} & m_b l\cos\theta - \dfrac{2J_r}{r} & 0\\[2mm]
m_b l\cos\theta - \dfrac{2J_r}{r} & I_{by} + m_b l^2 + 2J_r & 0\\[2mm]
0 & 0 & I_{bz} + K\sin^2\theta + 2I_{wd} + \big(m_w + \tfrac{J_w}{r^2}\big)\tfrac{d^2}{2}
\end{bmatrix}$$

$$h = \begin{bmatrix}
m_b l\sin\theta\,(\dot\theta^2 + \dot\psi^2) - M g\sin\alpha\cos\psi\\
m_b g l\,(\cos\alpha\sin\theta - \sin\alpha\cos\theta\cos\psi) + K\sin\theta\cos\theta\,\dot\psi^2\\
-2K\sin\theta\cos\theta\,\dot\theta\dot\psi - m_b l\sin\theta\,\dot s\dot\psi + m_b g l\sin\alpha\sin\theta\sin\psi
\end{bmatrix}$$

Kinematik: $\dot X = \dot s\cos\psi,\ \dot Y = \dot s\sin\psi$.

**Durum-uzay (doğrusal olmayan):** $x = [s, \theta, \psi, \dot s, \dot\theta, \dot\psi, X, Y]^\top$

$$\dot x = f(x, u, d) = \begin{bmatrix}\nu\\ M(\theta)^{-1}\big(h + Q\big)\\ \dot s\cos\psi\\ \dot s\sin\psi\end{bmatrix}$$

$M$'nin $s$–$\theta$ bloğu 2×2 olduğundan ters çevirme kapalı formda yapılır (hızlı).
SymPy'nin ürettiği ham ifadeler: [`results/ip1/turetilen_denklemler.txt`](../results/ip1/turetilen_denklemler.txt).

## 8. Denge noktaları

**Düz zemin:** $\theta^* = 0$, $\tau^* = 0$; $s$ ve $\psi$ keyfi (sürekli denge kümesi).

**Eğim α, yokuş yukarı bakarken** ($\psi = 0$, $\dot\nu = 0$):

$$\tau_\Sigma^* = \tau_R^* + \tau_L^* = M g r\sin\alpha,\qquad \sin(\theta^* - \alpha) = \frac{M r\sin\alpha}{m_b l}$$

Gövde düşeye göre yokuşa doğru $\theta^*-\alpha$ kadar eğilmelidir (θ zemin normalinden ölçülür).
Statik denge sınırları (`slope_limits`):

| Sınır | Koşul | Varsayılan robot |
|---|---|---|
| Geometrik | $M r\sin\alpha \le m_b l$ | sınır yok (oran 0.5) |
| Motor torku | $M g r\sin\alpha \le 2\tau_{max}$ | sınır yok ($\tau_{max}$ = 0.765 N·m) |
| Çekiş (kaymama) | $\tan\alpha \le \mu$ | beton: 38.7°, buz: 4.6° |

## 9. Doğrusallaştırma

Denge noktası etrafında $\delta\dot x = A\,\delta x + B\,\delta u + E\,\delta F_d$, 6 durumlu
($X, Y$ dinamiğe geri beslenmez). `linearize()` merkezi farklarla sayısal Jacobian alır;
`linearize_analytic()` düz zemin için kapalı formu verir — ikisi 10⁻¹¹ mertebesinde örtüşür.

Düz zeminde küçük açı yaklaşımıyla ($\sin\theta\approx\theta$, $\cos\theta\approx1$, ikinci derece
hız terimleri sıfır) $M_0 = M(0)$ olmak üzere:

$$M_0\begin{bmatrix}\ddot s\\ \ddot\theta\end{bmatrix} = \begin{bmatrix}0\\ m_b g l\end{bmatrix}\theta
+ \begin{bmatrix}-\tfrac{2b_m}{r^2} & \tfrac{2b_m}{r}\\ \tfrac{2b_m}{r} & -2b_m\end{bmatrix}\begin{bmatrix}\dot s\\ \dot\theta\end{bmatrix}
+ \begin{bmatrix}\tfrac1r & \tfrac1r\\ -1 & -1\end{bmatrix}u,
\qquad M_{33}(0)\,\ddot\psi = \frac{d}{2r}(\tau_R - \tau_L) - \frac{b_m d^2}{2r^2}\dot\psi$$

Sistem iki bağımsız alt sisteme ayrılır: **ileri–yunuslama** $(s,\theta,\dot s,\dot\theta)$ ← $\tau_\Sigma$
ve **sapma** $(\psi,\dot\psi)$ ← $\tau_\Delta = \tau_R-\tau_L$.

Varsayılan parametrelerle sayısal matrisler: [`results/ip1/dogrusal_model.md`](../results/ip1/dogrusal_model.md). Özet:

| Özellik | Değer |
|---|---|
| Açık çevrim kutupları | −9.18, −0.88, −0.56, 0, 0, **+8.59** 1/s |
| Kararsız mod | yunuslama; hata 81 ms'de ikiye katlanır |
| Kontrol edilebilirlik | tam ranklı (6) — alt sistemler ayrı ayrı da kontrol edilebilir |
| Gözlenebilirlik (2 enkoder + 2 jiroskop) | tam ranklı (6) |

Eğimde ($\alpha>0$) **ikinci bir kararsız kutup** ortaya çıkar. Özvektörü yalnızca $(\psi,\dot\psi)$
bileşenlidir: yokuşa doğru eğik gövdenin ağırlık bileşeni robotu yokuş aşağı döndürmeye çalışır
(α = 10°'de +1.68 1/s). Bu, eğimde sapma kontrolünün de etkin olması gerektiğini gösterir.

![Kutup haritası](../results/ip1/kutup_haritasi.png)

Kutup haritasından çıkarımlar:

- **KM yüksekliği:** Yük KM'yi yükselttikçe düşme modu yavaşlar (uzun sarkaç daha yavaş düşer) — ama
  yük aksa yakınsa (≈10 cm) kutup hızlanır.
- **Kütle:** Yüksek yerleştirilmiş yük önce kutbu yavaşlatır, ardından gövde/teker kütle oranı
  büyüdükçe hızlandırır. Yani yük değişimi kontrolcü açısından tek yönlü bir etki değildir (İP5'te
  adaptif kontrolün gerekçesi).

## 10. Doğrulama

| Test ([`tests/test_model.py`](../tests/test_model.py)) | Ne gösterir |
|---|---|
| `test_symbolic_derivation_matches_numeric_model` | Elle yazılan $M$, $h$, $Q$ SymPy türetmesiyle 20 rastgele durumda 10⁻⁹ bağıl hatayla aynı |
| `test_energy_is_conserved_without_friction_or_input` | Sürtünmesiz, girdisiz sistemde $T+V$ sabit (düz ve eğimli zemin) |
| `test_friction_dissipates_energy` | Sürtünme varken enerji monoton azalır |
| `test_equilibrium_is_stationary` | Kapalı form denge noktasında $\dot x = 0$ (−8°…10°) |
| `test_numeric_linearization_matches_analytic` | Sayısal ve analitik $A, B, E$ aynı |
| `test_open_loop_has_one_unstable_pole_and_is_controllable` | 1 kararsız kutup; kontrol edilebilir ve gözlenebilir |
| `test_nonlinear_and_linear_agree_for_small_angles` | Küçük açıda iki model %2 içinde |

**Doğrusallaştırmanın geçerlilik aralığı:** Kontrolsüz düşmede doğrusal modelin bağıl hatası
~25°'ye kadar %2'nin, ~40°'ye kadar %5'in altındadır. Kontrolcü tasarımı (İP4) için
|θ| < 20° bölgesi güvenle doğrusal kabul edilebilir.

![Doğrusallaştırma geçerliliği](../results/ip1/dogrusallastirma_gecerliligi.png)

## 11. Modelin geçersiz kaldığı koşullar

| Varsayım | Ne zaman bozulur | Simülasyonda nasıl izlenir |
|---|---|---|
| Kaymadan yuvarlanma | Gereken teğetsel kuvvet $\lvert F_t\rvert > \mu N$ (kaygan zemin, ani tork) | `WIPModel.contact()` → `friction_ratio`, `kayma_suresi_s` metriği |
| Teker zeminde | $N \le 0$ (sert sıçrama / büyük $\dot\theta^2$) | `contact().lift_off` |
| Küçük açı (yalnız doğrusal model) | \|θ\| ≳ 25° | §10 grafiği |
| Roll yok, eğimde sapma | Yan eğimde gövde yuvarlanması; yanal yerçekimi bileşeni kısıt kuvvetince karşılanır | — (modellenmedi) |
| Tork kaynağı motor | Hızlı akım değişimlerinde L/R gecikmesi | İP2: aktüatör ölü zamanı ile yaklaşıklanır |
| Rijit, boşluksuz dişli | Gerçek redüktörlerde 1–2° boşluk, sınır çevrimi üretir | İP6'da model–gözlem hatası olarak beklenir |

Kayma koşulu bir çıktı olarak hesaplanır, ancak kayma **dinamiği** (teker–zemin bağıl hızı) modelde
yoktur: kayma oluştuğunda simülasyon sonuçları fiziksel olarak güvenilir değildir ve bu durum
metriklerde raporlanır.

## 12. Kod kullanımı

```python
from sbr.model import DEFAULT_PARAMS, WIPModel, linearize, equilibrium, upright_state

model = WIPModel(DEFAULT_PARAMS, slope=0.0)
x = upright_state(theta0=0.1)                 # 0.1 rad eğik
xdot = model.derivative(x, tau=[0.2, 0.2])    # doğrusal olmayan model

ss = linearize(DEFAULT_PARAMS)                # A, B, C, D, E
print(ss.poles, ss.is_controllable())
ssd = ss.discretize(0.005)                    # 200 Hz ZOH
pitch = ss.pitch_subsystem()                  # 4 durum, girdi τ_Σ

heavy = DEFAULT_PARAMS.with_payload(mass=1.0, height=0.25)  # yük ekle
```

```bash
python simulation/ip1_analysis.py --sympy     # results/ip1/ çıktılarını üretir
python -m sbr.model.derivation                # türetmeyi terminale yazdırır (src/ içinden)
```
