# simulation

Çalışan simülasyon: sanal iki tekerli platform ve deney senaryoları.

| Betik | Ne yapar |
|---|---|
| `run_all.py` | Tüm deneyleri sırayla çalıştırır, `results/` klasörünü baştan üretir |
| `run_experiments.py` | D1–D6 senaryolarını seçilen kontrolcülerle çalıştırır; karşılaştırma grafikleri ve metrik tablosu |
| `sweep.py` | Bir parametreyi tarayarak başarısızlık sınırlarını bulur (gecikme, itme, yük) |
| `run_estimation.py` | Durum kestirimcilerini karşılaştırır (İP3) |
| `run_adaptive.py` | RLS tanılama ve adaptif LQR deneyleri (İP5) |
| `run_digital_twin.py` | Digital Twin doğrulaması (İP6) |
| `run_integrated.py` | Tam zincir; twin öngörüsü ile "gerçek robot" karşılaştırması (İP7) |
| `animate.py` | Robotun GIF animasyonu |

```bash
python simulation/run_experiments.py -s D3 -c pid lqr mpc --param push_N=8
python simulation/sweep.py delay
python simulation/animate.py -s D5 -c lqi
```

Senaryo tanımları `src/sbr/scenarios.py`, simülatör `src/sbr/simulator.py` içindedir.
