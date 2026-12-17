# simulation

Çalışan simülasyon: sanal iki tekerli platform ve deney senaryoları.

| Betik | Ne yapar |
|---|---|
| `run_experiments.py` | D1–D6 senaryolarını seçilen kontrolcülerle çalıştırır, karşılaştırma grafikleri ve metrik tablosu üretir |
| `sweep.py` | Bir parametreyi tarayarak kontrolcülerin başarısız olduğu koşulları bulur (gecikme, itme, yük) |

```bash
python simulation/run_experiments.py                       # hepsi
python simulation/run_experiments.py -s D3 -c pid lqr --param push_N=8
python simulation/sweep.py delay
```

Senaryo tanımları `src/sbr/scenarios.py`, simülatör `src/sbr/simulator.py` içindedir.
