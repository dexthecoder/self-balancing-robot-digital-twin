# İP1 — Dinamik Modelleme ve Doğrusallaştırma

Kod: [`src/sbr/dynamics.py`](../src/sbr/dynamics.py) · Parametreler: [`src/sbr/params.py`](../src/sbr/params.py) · Testler: [`tests/test_dynamics.py`](../tests/test_dynamics.py)

## 1. Sistem tanımı ve varsayımlar

Robot, düzlemsel bir **iki tekerli ters sarkaç** (Wheeled Inverted Pendulum, WIP) olarak modellenmiştir: iki teker aynı eksen etrafında birlikte döner, gövde bu eksene mafsallı rijit bir sarkaçtır.

| # | Varsayım | Sonucu / ne zaman geçersiz olur |
|---|---|---|
| V1 | Hareket düzlemseldir (sapma / yaw yok, iki teker aynı hızda) | Dönüş manevralarında geçersiz; yaw ayrı bir alt sistem olarak eklenebilir |
| V2 | Tekerler kaymadan yuvarlanır ($x = r\varphi$) | Düşük sürtünmeli zeminde, büyük torkta veya dik eğimde geçersiz (çekiş sınırı modellenmedi) |
| V3 | Gövde ve tekerler rijittir | Esnek gövde, gevşek bağlantılar modellenmez |
| V4 | Motor torku doğrudan girdidir (elektriksel dinamik ihmal) | Simülatörde isteğe bağlı birinci derece motor gecikmesi (`motor_tc`) ve tork–hız eğrisi ile kısmen telafi edilir |
| V5 | Sürtünme viskoz (doğrusal) kabul edilir; Coulomb terimi yalnızca "gerçek" tesiste bulunur | Düşük hızlarda (yapışma–kayma) nominal model hata yapar — İP6'da incelenecek |
| V6 | Zemin eğimi $\alpha$ sabit veya parça parça sabittir | Eğim geçişlerinde küçük bir model hatası oluşur |

Bu varsayımlar, Digital Twin doğrulamasında (İP6) "modelin yetersiz kaldığı koşulları" göstermek için bilinçli olarak tutulmuştur.

## 2. Koordinatlar ve parametreler

- $x$: teker ekseninin zemin boyunca konumu [m], $\theta$: gövdenin düşeyden sapma açısı [rad] ($\theta>0$: gövde $+x$ yönüne eğik)
- Durum: $s = [x,\ \theta,\ \dot x,\ \dot\theta]^T$, giriş: $\tau$ (tekerlere uygulanan toplam motor torku; gövdeye $-\tau$ tepki torku etki eder)
- Bozucular: gövde kütle merkezine etkiyen yatay kuvvet $F_d$, zemin eğimi $\alpha$

| Sembol | Açıklama | Nominal değer |
|---|---|---|
| $M$ | Gövde kütlesi | 1.20 kg |
| $l$ | Teker ekseni – gövde KM mesafesi | 0.12 m |
| $J_b$ | Gövde pitch atalet momenti (KM etrafında) | 5.0·10⁻³ kg·m² |
| $m_w$ | İki tekerin toplam kütlesi | 0.10 kg |
| $r$ | Teker yarıçapı | 0.040 m |
| $J_w$ | İki tekerin toplam atalet momenti | 8.0·10⁻⁵ kg·m² |
| $b_m$ | Motor/şanzıman viskoz sürtünmesi | 2.0·10⁻³ N·m·s/rad |
| $b_r$ | Yuvarlanma viskoz sürtünmesi | 0.05 N·s/m |
| $c_r$ | Coulomb yuvarlanma sürtünmesi | 0 (nominal) |
| $\tau_{max}$ | Toplam tork sınırı | 0.50 N·m |
| $\omega_{max}$ | Motor boşta hızı | 40 rad/s |

Nominal değerler 25 mm redüktörlü iki DC motor, 80 mm teker ve yaklaşık 20 cm gövdeye sahip küçük bir eğitim robotunu temsil edecek şekilde seçilmiştir.

## 3. Lagrange türetmesi

Eğimli zeminde teker merkezi $(x\cos\alpha,\ x\sin\alpha)$, gövde KM'si bunun $l(\sin\theta,\ \cos\theta)$ kadar ötesindedir. Teker mutlak dönme açısı $\varphi = x/r$, motorun gövdeye göre açısı $\varphi-\theta$'dır.

**Kinetik enerji**

$$T = \tfrac12\Big(M + m_w + \tfrac{J_w}{r^2}\Big)\dot x^2 + M l\cos(\theta+\alpha)\,\dot x\dot\theta + \tfrac12\big(Ml^2 + J_b\big)\dot\theta^2$$

**Potansiyel enerji**

$$V = (M+m_w)\,g\,x\sin\alpha + M g l\cos\theta$$

**Genelleştirilmiş kuvvetler** (motor işi $\tau\,d(\varphi-\theta)$, sürtünme ve itme kuvvetinin sanal işinden):

$$Q_x = \frac{\tau}{r} - \frac{b_m}{r}\Big(\frac{\dot x}{r}-\dot\theta\Big) - b_r\dot x - c_r\,\mathrm{sgn}(\dot x) + F_d\cos\alpha$$

$$Q_\theta = -\tau + b_m\Big(\frac{\dot x}{r}-\dot\theta\Big) + F_d\, l\cos\theta$$

**Hareket denklemleri** $\frac{d}{dt}\frac{\partial L}{\partial \dot q} - \frac{\partial L}{\partial q} = Q$:

$$
\underbrace{\begin{bmatrix} a_{11} & Ml\cos(\theta+\alpha) \\ Ml\cos(\theta+\alpha) & a_{22}\end{bmatrix}}_{\mathbf M(q)}
\begin{bmatrix}\ddot x\\ \ddot\theta\end{bmatrix}
=
\begin{bmatrix} Q_x + Ml\sin(\theta+\alpha)\dot\theta^2 - (M+m_w)g\sin\alpha \\ Q_\theta + Mgl\sin\theta \end{bmatrix}
$$

$a_{11} = M + m_w + J_w/r^2$, $a_{22} = Ml^2 + J_b$. $\det\mathbf M = a_{11}a_{22} - M^2l^2\cos^2(\cdot) > 0$ olduğundan kütle matrisi her durumda tersinirdir.

**Doğrulama** (`tests/test_dynamics.py`): sürtünmesiz ve girişsiz durumda $T+V$ 1 s boyunca $10^{-7}$ bağıl hata ile korunur; tork uygulandığında $\dot E = \tau\,\omega_{rel}$ güç dengesi sağlanır.

## 4. Durum uzayı ve doğrusallaştırma

Dik denge noktası $s=0,\ \tau=0,\ \alpha=0$ etrafında $\sin\theta\approx\theta$, $\cos\theta\approx 1$, $\dot\theta^2\approx 0$ alınarak:

$$\dot s = A s + B\tau,\qquad A = \begin{bmatrix} 0 & I \\ \mathbf M_0^{-1}G & \mathbf M_0^{-1}D\end{bmatrix},\quad B = \begin{bmatrix} 0 \\ \mathbf M_0^{-1}E\end{bmatrix}$$

$$G = \begin{bmatrix}0&0\\0&Mgl\end{bmatrix},\quad D = \begin{bmatrix}-\frac{b_m}{r^2}-b_r & \frac{b_m}{r}\\ \frac{b_m}{r} & -b_m\end{bmatrix},\quad E = \begin{bmatrix}1/r\\-1\end{bmatrix}$$

Nominal parametrelerle:

$$
A = \begin{bmatrix}
0 & 0 & 1 & 0\\
0 & 0 & 0 & 1\\
0 & -21.77 & -3.871 & 0.150\\
0 & 204.14 & 27.26 & -1.060
\end{bmatrix},\qquad
B = \begin{bmatrix}0\\0\\75.04\\-529.87\end{bmatrix}
$$

Analitik $A, B$ ile sayısal (merkezi fark) Jacobian $10^{-6}$ toleransla eşleşir.

**Açık çevrim kutupları:** $\{0,\ -16.55,\ +12.56,\ -0.95\}$ rad/s.
- $+12.56$ rad/s'lik kararsız kutup, gövdenin düşme zaman sabitinin $\approx 80$ ms olduğunu gösterir. Kontrol döngüsü bundan çok daha hızlı olmalıdır; bu yüzden kontrol frekansı 200 Hz (5 ms) seçilmiştir.
- $0$'daki kutup konumun integral doğasından gelir (robot herhangi bir $x$'te dengede durabilir).
- Kontrol edilebilirlik matrisi tam ranklıdır (rank 4), yani tek bir tork girişiyle hem açı hem konum kontrol edilebilir.
- Sistem **minimum fazlı değildir**: robotu ileri götürmek için önce tekerleri geri sürüp gövdeyi öne yatırmak gerekir. Bu, PID ile konum kontrolünü zorlaştıran temel nedendir (İP4).

Kontrolcü ayrık zamanda çalıştığından model, sıfırıncı derece tutucu (ZOH) ile $T_s = 5$ ms'de ayrıklaştırılır (`discretize`).

## 5. Denge analizi

**Eğimli zeminde durma.** $\ddot q = \dot q = 0$ koşulundan:

$$\tau_{eq} = (M+m_w)\,g\,r\sin\alpha,\qquad \sin\theta_{eq} = \frac{\tau_{eq}}{Mgl}$$

Robot yokuş yukarı bakarken öne eğilerek ve sürekli ileri tork uygulayarak durur. $\tau_{eq} > \tau_{max}$ ise bu eğimde duramaz (`max_holdable_slope`). Nominal parametrelerde tork sınırı yaklaşık 78°'ye kadar izin verir. Gerçekte sınırı teker–zemin çekiş katsayısı belirler; bu değer V2 varsayımı nedeniyle modelde yoktur ve İP6'da modelin yetersiz kaldığı bir koşul olarak ele alınacaktır.

**Sabit hızda gidiş.** Düz zeminde sabit $v$ hızı için:

$$\tau_{ss} = \Big(\frac{b_m}{r} + b_r r\Big)v,\qquad \sin\theta_{ss} = \frac{b_r r\, v}{Mgl}$$

Bu değerler LQR'da ileri besleme (feedforward) olarak kullanılır.

## 6. Modelin geçerlilik sınırları (İP6'da ölçüldü)
- **Doğrusallaştırma:** yaklaşık 10°'ye kadar yeterli; 100 ms ufukta θ₀ = 10°'de 1.2°, 20°'de 6.4°, 30°'de 14.7° fark ([05_digital_twin.md](05_digital_twin.md) S4).
- **Motor dinamiği (V4):** 12–15 ms'lik motor gecikmesi parametre güncellemesiyle açıklanamıyor; model yapısının genişletilmesi gerekiyor (S3).
- **Coulomb sürtünmesi (V5):** nominal twin'in 100 ms öngörü hatasını 1.2°'ye çıkarıyor; RLS ile c_r kestirilince 0.07°'ye iniyor.
- **Kayma (V2) ve yaw (V1):** bu çalışmada modellenmedi; gelecek çalışma olarak bırakıldı.
