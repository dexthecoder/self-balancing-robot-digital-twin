"""Sabit adımlı simülatör — İP2.

Yapı (her fizik adımında, varsayılan 1 kHz):

    referans ─► kontrolcü (200 Hz, ZOH) ─► motor modeli ─► doğrusal olmayan tesis (RK4)
                    ▲                                                │
                    └──── ölçüm = gecikmeli durum + gürültü ◄────────┘

* Tesis ("gerçek robot"), senaryonun zamanla değişebilen parametreleriyle
  (yük, sürtünme) simüle edilir; kontrolcü yalnızca kendi nominal modelini bilir.
* Motor modeli: birinci derece tork gecikmesi (motor_tc), tork doygunluğu ve
  doğrusal tork–hız eğrisi (ω_rel → ω_max iken kullanılabilir tork → 0).
* Ölçüm modeli: sensör gecikmesi (fizik adımı çözünürlüğünde) ve beyaz Gauss
  gürültüsü. İP3'te bu kısım IMU/enkoder modeli + durum kestirimcisi ile
  değiştirilecektir (``estimator`` argümanı).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Protocol

import numpy as np

from .dynamics import relative_wheel_speed, rk4_step
from .params import RobotParams


class Controller(Protocol):
    name: str

    def reset(self) -> None: ...

    def compute(self, t: float, s_hat: np.ndarray, x_ref: float, v_ref: float) -> float: ...


def _zero_ref(t: float) -> tuple[float, float]:
    return 0.0, 0.0


def _no_force(t: float) -> float:
    return 0.0


def _flat(t: float, x: float) -> float:
    return 0.0


@dataclass
class Scenario:
    """Tekrarlanabilir bir deney senaryosu (bkz. scenarios.py)."""

    name: str
    description: str
    t_end: float
    s0: np.ndarray = field(default_factory=lambda: np.zeros(4))
    reference: Callable[[float], tuple[float, float]] = _zero_ref  # t -> (x_ref, v_ref)
    push_force: Callable[[float], float] = _no_force  # t -> F_d [N]
    slope: Callable[[float, float], float] = _flat  # (t, x) -> α [rad]
    plant: Callable[[float], RobotParams] = field(default=lambda t: RobotParams())
    sensor_delay: float = 0.0  # [s]
    noise_std: np.ndarray = field(default_factory=lambda: np.zeros(4))  # durum başına σ
    events: list[tuple[float, str]] = field(default_factory=list)  # grafikler için


@dataclass
class SimConfig:
    dt: float = 1e-3  # fizik adımı [s]
    ctrl_dt: float = 5e-3  # kontrol periyodu [s]
    fall_angle: float = np.radians(60.0)  # bu açıyı aşarsa "düştü" kabul edilir
    seed: int = 0


@dataclass
class SimResult:
    scenario: str
    controller: str
    t: np.ndarray
    s: np.ndarray  # (N, 4) gerçek durum
    s_meas: np.ndarray  # (N, 4) kontrolcünün gördüğü durum (ZOH)
    tau_cmd: np.ndarray
    tau: np.ndarray  # tesise uygulanan (sınırlanmış) tork
    w_rel: np.ndarray
    x_ref: np.ndarray
    v_ref: np.ndarray
    F_d: np.ndarray
    alpha: np.ndarray
    compute_time: np.ndarray  # her kontrol çağrısının süresi [s]
    fallen: bool
    t_fall: float | None
    events: list[tuple[float, str]]


def motor_torque_limit(tau: float, w_rel: float, p: RobotParams) -> float:
    """Doğrusal tork–hız eğrisi ve stall torku ile sınırlama.

    Motor hız yönünde tork üretirken kullanılabilir tork τ_max(1 − |ω|/ω_max)'a
    düşer; frenleme yönünde τ_max'a kadar izin verilir.
    """
    if tau * w_rel > 0.0:
        avail = p.tau_max * max(0.0, 1.0 - abs(w_rel) / p.omega_max)
    else:
        avail = p.tau_max
    return float(np.clip(tau, -avail, avail))


def simulate(
    controller: Controller,
    scenario: Scenario,
    config: SimConfig | None = None,
    estimator=None,
) -> SimResult:
    cfg = config or SimConfig()
    rng = np.random.default_rng(cfg.seed)
    n = int(round(scenario.t_end / cfg.dt))
    k_ctrl = max(1, int(round(cfg.ctrl_dt / cfg.dt)))
    d = int(round(scenario.sensor_delay / cfg.dt))
    noise_std = np.asarray(scenario.noise_std, dtype=float)

    t_arr = np.arange(n) * cfg.dt
    S = np.zeros((n, 4))
    S_meas = np.zeros((n, 4))
    tau_cmd_arr = np.zeros(n)
    tau_arr = np.zeros(n)
    w_arr = np.zeros(n)
    xr_arr = np.zeros(n)
    vr_arr = np.zeros(n)
    F_arr = np.zeros(n)
    a_arr = np.zeros(n)
    ctimes: list[float] = []

    controller.reset()
    if estimator is not None:
        estimator.reset()

    s = np.asarray(scenario.s0, dtype=float).copy()
    tau_cmd = 0.0
    tau_act = 0.0
    s_meas = s.copy()
    fallen, t_fall = False, None
    last = n

    for i in range(n):
        t = t_arr[i]
        S[i] = s
        p = scenario.plant(t)
        x_ref, v_ref = scenario.reference(t)

        # --- Kontrol (ZOH, ctrl_dt periyodunda) ---
        if i % k_ctrl == 0:
            delayed = S[max(0, i - d)]
            meas = delayed + noise_std * rng.standard_normal(4)
            s_meas = estimator.update(t, meas) if estimator is not None else meas
            t0 = time.perf_counter()
            tau_cmd = float(controller.compute(t, s_meas, x_ref, v_ref))
            ctimes.append(time.perf_counter() - t0)

        # --- Motor dinamiği ve sınırlar ---
        if p.motor_tc > 0.0:
            tau_act += (tau_cmd - tau_act) * (1.0 - np.exp(-cfg.dt / p.motor_tc))
        else:
            tau_act = tau_cmd
        w_rel = relative_wheel_speed(s, p)
        tau = motor_torque_limit(tau_act, w_rel, p)

        F = scenario.push_force(t)
        alpha = scenario.slope(t, s[0])

        S_meas[i] = s_meas
        tau_cmd_arr[i] = tau_cmd
        tau_arr[i] = tau
        w_arr[i] = w_rel
        xr_arr[i], vr_arr[i] = x_ref, v_ref
        F_arr[i] = F
        a_arr[i] = alpha

        if abs(s[1]) > cfg.fall_angle:
            fallen, t_fall, last = True, float(t), i + 1
            break

        s = rk4_step(s, tau, p, cfg.dt, F, alpha)

    sl = slice(0, last)
    return SimResult(
        scenario=scenario.name,
        controller=getattr(controller, "name", type(controller).__name__),
        t=t_arr[sl],
        s=S[sl],
        s_meas=S_meas[sl],
        tau_cmd=tau_cmd_arr[sl],
        tau=tau_arr[sl],
        w_rel=w_arr[sl],
        x_ref=xr_arr[sl],
        v_ref=vr_arr[sl],
        F_d=F_arr[sl],
        alpha=a_arr[sl],
        compute_time=np.asarray(ctimes),
        fallen=fallen,
        t_fall=t_fall,
        events=list(scenario.events),
    )
