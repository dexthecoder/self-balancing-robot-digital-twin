"""Kontrolcüler — İP4 ve İP5.

Ortak arayüz (bkz. simulator.Controller):
    reset()                              → iç durumları sıfırlar
    compute(t, s_hat, x_ref, v_ref) → τ  → kontrol periyodunda bir kez çağrılır
"""

from .lqr import LQRController, dlqr
from .pid import CascadedPID


def _mpc(p, dt, **kw):
    from .mpc import MPCController  # cvxpy yalnızca gerektiğinde yüklenir

    return MPCController(p, dt, **kw)


def _adaptive(p, dt, **kw):
    from .adaptive import AdaptiveLQR

    return AdaptiveLQR(p, dt, **kw)


CONTROLLERS = {
    "pid": CascadedPID,
    "lqr": LQRController,
    "lqi": lambda p, dt, **kw: LQRController(p, dt, integral=True, **kw),
    "mpc": _mpc,
    "adaptif": _adaptive,
}

__all__ = ["CascadedPID", "LQRController", "dlqr", "CONTROLLERS"]
