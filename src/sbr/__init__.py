"""Self-Balancing Robot with System Identification and Digital Twin (G13 - Konu 08).

Alt modüller:
    params      Robot fiziksel parametreleri
    dynamics    Doğrusal olmayan hareket denklemleri ve doğrusallaştırma (İP1)
    simulator   Sabit adımlı simülatör, aktüatör/sensör modelleri (İP2)
    scenarios   Tekrarlanabilir deney senaryoları D1–D6 (İP2, İP7)
    metrics     Performans metrikleri (İP7)
    controllers PID, LQR (İP4) ve ileride MPC / adaptif kontrolcüler
"""

from .params import RobotParams

__all__ = ["RobotParams"]
__version__ = "0.1.0"
