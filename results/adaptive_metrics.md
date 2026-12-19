# İP5 — Sistem tanılama ve adaptif kontrol

Kontrolcüler nominal modelle başlar; tesis senaryoda değişir. "kestirim" satırları RLS'nin koşu sonundaki parametre kestirimleridir.

| Deney | Kontrolcü | Düştü mü | θ maks [°] | Konum RMS [m] | Enerji [J] | Hesaplama [µs] |
|---|---|---|---|---|---|---|
| D4 (+1 kg @ 0.30 m) | LQI | EVET | 60.057 | 0.030 | 3.537 | 13.691 |
| D4 (+1 kg @ 0.30 m) | Adaptif | hayır | 4.718 | 0.029 | 0.527 | 83.151 |
|   kestirim | M̂=2.174 (gerçek 2.200) kg, l̂=19.48 (gerçek 20.18) cm, Ĵ_b=25.12 (gerçek 22.67)·10⁻³ kg·m² |  |  |  |  |  |
| D5 (6° yokuş, c_r 0.3 N) | LQI | hayır | 4.755 | 0.019 | 1.745 | 12.832 |
| D5 (6° yokuş, c_r 0.3 N) | Adaptif | hayır | 4.793 | 0.019 | 1.789 | 75.435 |
|   kestirim | d̂_x=1.41 N (gerçek 1.33), ĉ_r=0.13 N (gerçek 0.30), b̂_r=0.067 (gerçek 0.050) |  |  |  |  |  |
| D3 (5 N itme) | Adaptif | hayır | 11.483 | 0.038 | 0.229 | 82.111 |
|   kestirim | itme reddedildi (1 olay, kalıcı değişim: 0); M̂=1.208 kg (gerçek 1.200) |  |  |  |  |  |
| D6 gürültü ×0 (gecikmesiz) | RLS (yalnızca kestirim) | hayır | — | — | — | — |
|   kestirim | M̂=1.208 kg, l̂=11.94 cm (gerçek 1.20 kg, 12 cm); artık RMS 0.0000 N·m |  |  |  |  |  |
| D6 gürültü ×0.5 (gecikmesiz) | RLS (yalnızca kestirim) | hayır | — | — | — | — |
|   kestirim | M̂=0.510 kg, l̂=5.13 cm (gerçek 1.20 kg, 12 cm); artık RMS 0.0019 N·m |  |  |  |  |  |
| D6 gürültü ×1 (gecikmesiz) | RLS (yalnızca kestirim) | hayır | — | — | — | — |
|   kestirim | M̂=0.463 kg, l̂=5.60 cm (gerçek 1.20 kg, 12 cm); artık RMS 0.0023 N·m |  |  |  |  |  |
