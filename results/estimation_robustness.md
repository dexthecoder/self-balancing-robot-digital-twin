# İP3 — Gecikme varsayımı yanlış olduğunda sağlamlık

Kestirimci gecikmeyi **10 ms** varsayıyor; gerçek gecikme sütunlarda. Hücre: θ kestirim RMSE / son 1.5 s θ tepe-tepe salınımı. Senaryo D6, 8 s.

| Kontrolcü | Kestirimci | 0 ms | 5 ms | 10 ms | 15 ms | 20 ms |
|---|---|---|---|---|---|---|
| LQR | KF+GT | **düştü** | **düştü** | 0.47° / 0.2° | **düştü** | **düştü** |
| LQR | KF-tilt+GT | 1.20° / 2.3° | 1.65° / 1.6° | 1.30° / 0.3° | 1.30° / 2.7° | 1.48° / 1.3° |
| LQR-yumuşak | KF+GT | **düştü** | 2.11° / 0.9° | 0.47° / 0.2° | 2.29° / 2.5° | **düştü** |
| LQR-yumuşak | KF-tilt+GT | 1.72° / 0.3° | 1.36° / 0.2° | 1.71° / 0.4° | 1.27° / 0.4° | 1.17° / 0.4° |
