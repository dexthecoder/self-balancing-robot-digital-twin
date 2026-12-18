# simulation

Çalışan simülasyon: sanal iki tekerli platform ve deney senaryoları.

| Betik | Ne yapar |
|---|---|
| `ip1_analysis.py` | Doğrusal model raporu, kutup haritası, doğrusallaştırma geçerliliği → `results/ip1/` |
| `run_scenario.py` | Tek senaryoyu parametreleriyle çalıştırır, metrik/grafik/GIF/CSV üretir |
| `run_all.py` | D1–D6 + parametre taramaları → `results/ip2/` ve `ozet.csv` |

```bash
python simulation/run_scenario.py D3 --set force=12 --animate
python simulation/run_scenario.py D4 --list     # parametreleri göster
python simulation/run_all.py --animate
```

Ayrıntılar: [docs/ip2_simulasyon.md](../docs/ip2_simulasyon.md)
