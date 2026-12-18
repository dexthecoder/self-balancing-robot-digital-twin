# src

Kaynak kodlar — `sbr` Python paketi.

| Modül | İş paketi | İçerik |
|---|---|---|
| `sbr/model/params.py` | İP1 | Robot, motor ve zemin parametreleri; yük ekleme (paralel eksen) |
| `sbr/model/derivation.py` | İP1 | Lagrange–d'Alembert ile sembolik (SymPy) türetme |
| `sbr/model/dynamics.py` | İP1 | Doğrusal olmayan model `WIPModel`, enerji, temas/kayma teşhisi |
| `sbr/model/linearize.py` | İP1 | Denge noktası, eğim sınırları, doğrusallaştırma, `StateSpace` |
| `sbr/sim/simulator.py` | İP2 | `Scenario`, `Simulator` (RK4 + ZOH kontrol), `SimResult` |
| `sbr/sim/actuators.py` | İP2 | DC motor sürücüsü (akım/gerilim sınırı, zıt-EMK) |
| `sbr/sim/sensors.py` | İP2 | IMU ve enkoder modelleri (gecikme, gürültü, bias, nicemleme) |
| `sbr/sim/events.py` | İP2 | İtme/tork bozucuları; yük, zemin, eğim, gecikme olayları |
| `sbr/sim/scenarios.py` | İP2 | D1–D6 deney senaryoları ve parametre taramaları |
| `sbr/sim/controllers.py` | İP2 | Kontrolcü arayüzü, açık çevrim, temel LQI |
| `sbr/sim/metrics.py` | İP2 | Deney metrikleri |
| `sbr/sim/visualize.py` | İP2 | Grafikler ve animasyon |

Sonraki iş paketleri: `sbr/estimation/` (İP3), `sbr/control/` (İP4), `sbr/identification/` (İP5).
