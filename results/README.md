# results

Test ve deney çıktıları: grafikler, metrik tabloları, log dosyaları.

Tüm dosyalar betiklerle yeniden üretilebilir (sabit tohum, `seed=0`):

```bash
python simulation/run_experiments.py   # D1–D6 × {PID, LQR, LQI}
python simulation/sweep.py all         # gecikme, itme, yük taramaları
```

| Dosya | İçerik |
|---|---|
| `D1_karsilastirma.png` … `D6_karsilastirma.png` | Her senaryoda kontrolcülerin θ, x, ẋ, τ zaman cevapları |
| `metrics.md`, `metrics.csv` | Tüm koşuların metrikleri |
| `sweep_delay.png/.csv` | Algılama gecikmesi 0–40 ms → kalıcı salınım genliği |
| `sweep_push.png/.csv` | İtme kuvveti 2–20 N → en büyük eğim, düşme |
| `sweep_payload.png/.csv` | Yük 0–1.6 kg → konum takip hatası |

Yorumlar: [docs/02_kontrol.md](../docs/02_kontrol.md)
