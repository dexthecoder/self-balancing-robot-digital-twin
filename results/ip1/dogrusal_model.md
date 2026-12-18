# İP1 — Doğrusallaştırılmış model (düz zemin, dik denge)

Otomatik üretilmiştir: `python simulation/ip1_analysis.py`

## Parametreler

| Parametre | Değer |
|---|---|
| m_b | 1.2 |
| l | 0.1 |
| I_bx | 0.00832 |
| I_by | 0.0064 |
| I_bz | 0.0032 |
| m_w | 0.15 |
| r | 0.04 |
| I_wa | 0.00012 |
| I_wd | 6e-05 |
| d | 0.18 |
| g | 9.81 |
| J_r | 0.00045 |
| τ_max (teker başına) | 0.765 N·m |
| yüksüz teker hızı | 40.0 rad/s (1.60 m/s) |

## Sürekli zaman durum-uzay modeli  δẋ = A δx + B δu

x = [s, θ, ψ, ṡ, θ̇, ψ̇], u = [τ_R, τ_L]

### A

| | s | θ | ψ | ṡ | θ̇ | ψ̇ |
|---|---|---|---|---|---|---|
| **s** | 0 | 0 | 0 | 1 | 0 | 0 |
| **θ** | 0 | 0 | 0 | 0 | 1 | 0 |
| **ψ** | 0 | 0 | 0 | 0 | 0 | 1 |
| **ṡ** | 0 | -3.458 | 0 | -0.8736 | 0.03495 | 0 |
| **θ̇** | 0 | 78.46 | 0 | 7.004 | -0.2802 | 0 |
| **ψ̇** | 0 | 0 | 0 | 0 | 0 | -0.8788 |

### B

| | τ_R | τ_L |
|---|---|---|
| **s** | 0 | 0 |
| **θ** | 0 | 0 |
| **ψ** | 0 | 0 |
| **ṡ** | 17.47 | 17.47 |
| **θ̇** | -140.1 | -140.1 |
| **ψ̇** | 195.3 | -195.3 |

### E (itme kuvveti, h = 0.15 m)

| | F_d |
|---|---|
| **s** | 0 |
| **θ** | 0 |
| **ψ** | 0 |
| **ṡ** | 0.1408 |
| **θ̇** | 7.061 |
| **ψ̇** | 0 |

## Açık çevrim kutupları

-9.177, -0.879, -0.563, +0.000, +0.000, +8.586

- Kararsız kutup: **8.59 1/s** → hata her 81 ms'de ikiye katlanır.
- Kontrol edilebilir: **True**; enkoder + jiroskop ile gözlenebilir: **True**
- İleri–yunuslama alt sistemi kontrol edilebilir: True; sapma alt sistemi: True

## Eğimde statik denge sınırları (beton)

| Sınır | Açı |
|---|---|
| geometrik | 90.0° |
| tork | 90.0° |
| cekis | 38.7° |
| etkin | 38.7° |

## Eğimde denge noktası

| α | θ* (normale göre) | θ* − α (düşeye göre) | τ_Σ* | kararsız kutuplar |
|---|---|---|---|---|
| 0° | 0.00° | 0.00° | 0.000 N·m | 8.59 |
| 5° | 7.50° | 2.50° | 0.051 N·m | 0.72, 8.56 |
| 10° | 14.98° | 4.98° | 0.102 N·m | 1.68, 8.49 |
| 15° | 22.44° | 7.44° | 0.152 N·m | 2.54, 8.37 |
| 20° | 29.85° | 9.85° | 0.201 N·m | 3.26, 8.23 |

Eğimde ikinci kararsız kutup sapma eksenindedir: yokuşa doğru eğik gövdenin ağırlık bileşeni robotu yokuş aşağı döndürmeye çalışır.
