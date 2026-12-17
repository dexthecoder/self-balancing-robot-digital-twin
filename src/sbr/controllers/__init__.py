"""Kontrolcüler — İP4.

Ortak arayüz (bkz. simulator.Controller):
    reset()                              → iç durumları sıfırlar
    compute(t, s_hat, x_ref, v_ref) → τ  → kontrol periyodunda bir kez çağrılır
"""

from .lqr import LQRController, dlqr
from .pid import CascadedPID

CONTROLLERS = {
    "pid": CascadedPID,
    "lqr": LQRController,
    "lqi": lambda p, dt, **kw: LQRController(p, dt, integral=True, **kw),
}

__all__ = ["CascadedPID", "LQRController", "dlqr", "CONTROLLERS"]
