# İP6 — Digital Twin doğrulaması

Twin: nominal parametreli doğrusal olmayan model (İP1). Veri: D2 hareketi, nominal LQI, her satırdaki tesiste. Hata, twin'in gözlenen durumdan başlatılıp kayıtlı komutlarla h ileri öngördüğü θ ile gerçek θ arasındadır. Uyum (fit) = 100·(1 − ‖e‖/‖y − ȳ‖).

## S1–S3: Öngörü hatası, nominal ve güncellenmiş twin

| Tesis | θ RMSE @5 ms [°] | θ RMSE @25 ms [°] | θ RMSE @50 ms [°] | θ RMSE @100 ms [°] | θ RMSE @250 ms [°] | Uyum @100 ms [%] | Güncel twin θ RMSE @100 ms [°] | Güncel twin uyum @100 ms [%] |
|---|---|---|---|---|---|---|---|---|
| Özdeş tesis | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 100.0 | 0.0155 | 99.3 |
| Yük +0.4 kg | 0.0022 | 0.0543 | 0.2158 | 0.9028 | 9.5663 | 57.8 | 0.0119 | 99.4 |
| Coulomb 0.3 N | 0.0030 | 0.0737 | 0.2912 | 1.2088 | 12.5954 | 47.9 | 0.0711 | 96.9 |
| Viskoz ×2 | 0.0051 | 0.1251 | 0.4962 | 2.0727 | 19.6056 | 13.1 | 0.0110 | 99.5 |
| Motor gecikmesi 15 ms | 0.0006 | 0.0135 | 0.0443 | 0.1373 | 1.2674 | 94.2 | 0.1178 | 95.0 |
| Gerçek robot | 0.0039 | 0.0954 | 0.3771 | 1.5717 | 15.9572 | 30.7 | 0.0990 | 95.6 |

**RLS ile tanılanan parametreler** (gerçek değerler parantez içinde)

| Tesis | M [kg] | l [cm] | J_b [10⁻³ kg·m²] | b_m [10⁻³] | b_r | c_r [N] |
|---|---|---|---|---|---|---|
| Özdeş tesis | 1.201 (1.200) | 11.97 (12.00) | 4.95 (5.00) | 2.01 (2.00) | 0.049 (0.050) | 0.000 (0.000) |
| Yük +0.4 kg | 1.600 (1.600) | 15.17 (15.25) | 10.11 (10.07) | 2.02 (2.00) | 0.049 (0.050) | 0.001 (0.000) |
| Coulomb 0.3 N | 1.223 (1.200) | 11.79 (12.00) | 5.02 (5.00) | 1.95 (2.00) | 0.034 (0.050) | 0.326 (0.300) |
| Viskoz ×2 | 1.195 (1.200) | 12.01 (12.00) | 4.88 (5.00) | 4.04 (4.00) | 0.057 (0.100) | 0.002 (0.000) |
| Motor gecikmesi 15 ms | 1.201 (1.200) | 11.89 (12.00) | 5.55 (5.00) | 1.95 (2.00) | 0.054 (0.050) | 0.000 (0.000) |
| Gerçek robot | 1.325 (1.320) | 12.95 (13.00) | 6.48 (6.00) | 2.95 (3.00) | 0.050 (0.070) | 0.151 (0.150) |

## S4: Doğrusallaştırma hatası (h = 100 ms, sıfır tork)

| θ₀ [°] | Fark [°] |
|---|---|
| 0 | 0.000 |
| 5 | 0.172 |
| 10 | 1.188 |
| 15 | 3.323 |
| 20 | 6.442 |
| 25 | 10.307 |
| 30 | 14.704 |
| 35 | 19.467 |
| 40 | 24.475 |
| 45 | 29.640 |

## S5: Çevrim içi güncellenen twin (D4, +1 kg @ 0.30 m, t > 3.5 s)

- Nominal twin 100 ms θ öngörü RMSE: **1.976°**
- RLS ile güncellenen twin: **0.090°**
