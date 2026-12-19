"""Tekrarlanabilir deney senaryoları D1–D6 (README §8).

Her senaryo bir fabrika fonksiyonudur; değişen parametre anahtar kelime
argümanı olarak verilir, böylece parametre taramaları (sweep) yapılabilir:

    make_scenario("D3", push_N=8.0)
"""

from __future__ import annotations

from typing import Callable

import numpy as np

from .params import RobotParams
from .simulator import Scenario

NOMINAL = RobotParams()


# ---------------------------------------------------------------------- #
# Referans profilleri
# ---------------------------------------------------------------------- #
def trapezoid_profile(
    t0: float, distance: float, v_max: float, a_max: float, x_start: float = 0.0
) -> Callable[[float], tuple[float, float]]:
    """t0 anında başlayan, x_start'tan x_start+distance'a trapez hız profili.

    Mesafe kısaysa profil üçgene dönüşür. (x_ref, v_ref) döndürür.
    """
    sgn = np.sign(distance) or 1.0
    D = abs(distance)
    t_acc = v_max / a_max
    if a_max * t_acc**2 > D:  # üçgen profil
        t_acc = np.sqrt(D / a_max)
        v_peak = a_max * t_acc
        t_cruise = 0.0
    else:
        v_peak = v_max
        t_cruise = (D - a_max * t_acc**2) / v_peak
    T = 2 * t_acc + t_cruise

    def ref(t: float) -> tuple[float, float]:
        tau = t - t0
        if tau <= 0:
            return x_start, 0.0
        if tau < t_acc:
            x, v = 0.5 * a_max * tau**2, a_max * tau
        elif tau < t_acc + t_cruise:
            x, v = 0.5 * a_max * t_acc**2 + v_peak * (tau - t_acc), v_peak
        elif tau < T:
            td = T - tau
            x, v = D - 0.5 * a_max * td**2, a_max * td
        else:
            x, v = D, 0.0
        return x_start + sgn * x, sgn * v

    ref.t_end = t0 + T  # type: ignore[attr-defined]
    return ref


def pulse(t_start: float, duration: float, amplitude: float) -> Callable[[float], float]:
    def f(t: float) -> float:
        return amplitude if t_start <= t < t_start + duration else 0.0

    return f


# ---------------------------------------------------------------------- #
# Senaryolar
# ---------------------------------------------------------------------- #
def d1_initial_tilt(theta0_deg: float = 10.0, t_end: float = 4.0, base: RobotParams = NOMINAL) -> Scenario:
    return Scenario(
        name="D1",
        plant=lambda t: base,
        description=f"Başlangıçta dengelenme (θ0 = {theta0_deg:g}°)",
        t_end=t_end,
        s0=np.array([0.0, np.radians(theta0_deg), 0.0, 0.0]),
    )


def d2_tracking(
    distance: float = 1.0, v_max: float = 0.4, a_max: float = 0.5, t_end: float = 7.0,
    base: RobotParams = NOMINAL,
) -> Scenario:
    ref = trapezoid_profile(0.5, distance, v_max, a_max)
    return Scenario(
        name="D2",
        plant=lambda t: base,
        description=f"Konum/hız takibi ({distance:g} m, v_max = {v_max:g} m/s)",
        t_end=t_end,
        reference=ref,
        events=[(0.5, "hareket başlar"), (ref.t_end, "hedefe varış")],
    )


def d3_push(
    push_N: float = 5.0, duration: float = 0.1, t_end: float = 4.0, base: RobotParams = NOMINAL
) -> Scenario:
    return Scenario(
        name="D3",
        plant=lambda t: base,
        description=f"Dış itme ({push_N:g} N × {duration * 1e3:g} ms)",
        t_end=t_end,
        push_force=pulse(1.0, duration, push_N),
        events=[(1.0, "itme")],
    )


def d4_payload(
    payload_kg: float = 0.4, payload_h: float = 0.25, t_change: float = 1.0, t_end: float = 7.0,
    base: RobotParams = NOMINAL,
) -> Scenario:
    loaded = base.with_payload(payload_kg, payload_h)
    ref = trapezoid_profile(2.0, 0.6, 0.3, 0.5)
    return Scenario(
        name="D4",
        description=f"Yük değişimi (+{payload_kg:g} kg @ {payload_h:g} m), ardından 0.6 m hareket",
        t_end=t_end,
        reference=ref,
        plant=lambda t: loaded if t >= t_change else base,
        events=[(t_change, "yük eklendi"), (2.0, "hareket başlar")],
    )


def d5_terrain(
    slope_deg: float = 6.0, c_r: float = 0.3, slope_start: float = 0.3, t_end: float = 9.0,
    base: RobotParams = NOMINAL,
) -> Scenario:
    alpha = np.radians(slope_deg)
    plant = base.replace(c_r=max(c_r, base.c_r))
    ref = trapezoid_profile(0.5, 1.0, 0.25, 0.4)
    return Scenario(
        name="D5",
        description=f"Zemin değişimi (x > {slope_start:g} m'de {slope_deg:g}° yokuş, c_r = {c_r:g} N)",
        t_end=t_end,
        reference=ref,
        slope=lambda t, x: alpha if x > slope_start else 0.0,
        plant=lambda t: plant,
        events=[(0.5, "hareket başlar")],
    )


def d6_delay_noise(
    delay_ms: float = 10.0, noise_scale: float = 1.0, push_N: float = 3.0, t_end: float = 5.0,
    base: RobotParams = NOMINAL,
) -> Scenario:
    # Not: ~10 ms üzerindeki gecikmelerde nominal ayarlı kontrolcüler tork
    # sınırında kalıcı salınıma (limit cycle) girer; bkz. simulation/sweep.py.
    # Tipik sensör gürültüsü (σ): enkoderden konum/hız, IMU'dan açı/açısal hız
    base_noise = np.array([1e-3, np.radians(0.5), 0.01, np.radians(2.0)])
    return Scenario(
        name="D6",
        plant=lambda t: base,
        description=f"Algılama gecikmesi ({delay_ms:g} ms) ve gürültü (×{noise_scale:g})",
        t_end=t_end,
        s0=np.array([0.0, np.radians(5.0), 0.0, 0.0]),
        push_force=pulse(2.5, 0.1, push_N),
        sensor_delay=delay_ms * 1e-3,
        noise_std=noise_scale * base_noise,
        events=[(2.5, "itme")],
    )


SCENARIOS: dict[str, Callable[..., Scenario]] = {
    "D1": d1_initial_tilt,
    "D2": d2_tracking,
    "D3": d3_push,
    "D4": d4_payload,
    "D5": d5_terrain,
    "D6": d6_delay_noise,
}


def make_scenario(name: str, **kwargs) -> Scenario:
    """Senaryo üretir. ``base`` ile tesis (ör. params.REAL_ROBOT) seçilebilir."""
    try:
        return SCENARIOS[name.upper()](**kwargs)
    except KeyError:
        raise ValueError(f"Bilinmeyen senaryo: {name}. Seçenekler: {list(SCENARIOS)}") from None
