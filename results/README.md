# results

Test ve deney çıktıları: grafikler, metrik tabloları, animasyonlar.

Tüm dosyalar betiklerle yeniden üretilebilir (sabit rastgele tohum):

```bash
python simulation/run_all.py
```

Hesaplama süresi sütunları (µs) ölçüldükleri makinenin o anki yüküne göre değişir; karşılaştırmalar oran olarak okunmalıdır.

| Dosya | İçerik | Betik |
|---|---|---|
| `D1_karsilastirma.png` … `D6_karsilastirma.png` | Her senaryoda 5 kontrolcünün θ, x, ẋ, τ cevapları | run_experiments.py |
| `metrics.md`, `metrics.csv` | Kontrolcü karşılaştırma metrikleri (İP4) | run_experiments.py |
| `sweep_delay.*` | Algılama gecikmesi 0–40 ms → kalıcı salınım genliği | sweep.py |
| `sweep_push.*` | İtme 2–20 N → en büyük eğim, düşme | sweep.py |
| `sweep_payload.*` | Yük 0–1.6 kg (0.25 m) → konum hatası | sweep.py |
| `estimation_metrics.*` | Kestirimci × gecikme karşılaştırması (İP3) | run_estimation.py |
| `estimation_robustness.md` | Gecikme varsayımı yanlışken sağlamlık | run_estimation.py |
| `kestirim_zaman.png` | D2 hareketinde θ ve ẋ kestirimleri | run_estimation.py |
| `sweep_delay_estimator.*`, `sweep_delay_mismatch.*` | Kestirimcilerle gecikme toleransı | run_estimation.py |
| `adaptif_D4.png`, `adaptif_D5.png` | Adaptif LQR ve RLS kestirimleri (İP5) | run_adaptive.py |
| `sweep_payload_adaptive.png` | Yük taraması: sabit LQI vs adaptif | run_adaptive.py |
| `adaptive_metrics.md` | İP5 özet tablosu | run_adaptive.py |
| `dt_ufuk.png` | Twin öngörü hatasının ufukla büyümesi (İP6) | run_digital_twin.py |
| `dt_guncelleme.png` | Model güncellemenin etkisi | run_digital_twin.py |
| `dt_dogrusallastirma.png` | Doğrusallaştırmanın geçerlilik sınırı | run_digital_twin.py |
| `dt_cevrimici.png` | Çevrim içi güncellenen twin | run_digital_twin.py |
| `dt_metrics.md` | İP6 tabloları | run_digital_twin.py |
| `entegre_D*_gercek.png` | Gerçek robot, tam zincir (sensör + KF + kontrolcü) | run_integrated.py |
| `integrated_metrics.*` | Twin öngörüsü vs gerçek robot, sıralama uyumu (İP7) | run_integrated.py |
| `animasyon_D3_lqi.gif`, `animasyon_D4_adaptif.gif` | Çalışan simülasyonun animasyonu | animate.py |

Yorumlar: [docs/RAPOR.md](../docs/RAPOR.md)
