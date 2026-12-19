"""Performans metrikleri (README §8).

Kararlılık, takip, enerji ve hesaplama maliyeti boyutlarında ölçüm yapar;
kontrolcüler yalnızca hata açısından değil bu ödünleşimler açısından da
karşılaştırılır.
"""

from __future__ import annotations

import numpy as np

from .simulator import SimResult


def settling_time(t: np.ndarray, err: np.ndarray, band: float) -> float:
    """|err| değerinin band içinde kalıcı olarak kaldığı ilk an [s].

    Sinyal hiç band dışına çıkmadıysa 0, sonda hâlâ dışarıdaysa NaN.
    """
    outside = np.nonzero(np.abs(err) > band)[0]
    if outside.size == 0:
        return 0.0
    k = outside[-1]
    if k >= len(t) - 1:
        return float("nan")
    return float(t[k + 1])


def compute_metrics(res: SimResult, theta_band_deg: float = 1.0, x_band: float = 0.02) -> dict:
    t = res.t
    dt = t[1] - t[0] if len(t) > 1 else 0.0
    th = np.degrees(res.s[:, 1])
    ex = res.s[:, 0] - res.x_ref
    ev = res.s[:, 2] - res.v_ref
    power = res.tau * res.w_rel

    # Aşım: referansın son değerine göre, hareket yönünde hedefi geçme miktarı
    dx_ref = res.x_ref[-1] - res.x_ref[0]
    if abs(dx_ref) > 1e-9:
        x_overshoot = float(max(0.0, np.max(np.sign(dx_ref) * (res.s[:, 0] - res.x_ref[-1]))))
    else:
        x_overshoot = float("nan")

    # Doygunluk: motor tork sınırının (stall veya tork–hız eğrisi) aktif olduğu süre oranı
    sat = res.limited if res.limited.size == len(res.t) else np.abs(res.tau_cmd - res.tau) > 1e-6

    return {
        "fallen": bool(res.fallen),
        "theta_rms_deg": float(np.sqrt(np.mean(th**2))),
        "theta_max_deg": float(np.max(np.abs(th))),
        "theta_settle_s": settling_time(t, th, theta_band_deg),
        "x_err_rms_m": float(np.sqrt(np.mean(ex**2))),
        "x_err_max_m": float(np.max(np.abs(ex))),
        "x_err_final_m": float(ex[-1]),
        "x_settle_s": settling_time(t, ex, x_band),
        "x_overshoot_m": x_overshoot,
        "v_err_rms_mps": float(np.sqrt(np.mean(ev**2))),
        "energy_J": float(np.sum(np.abs(power)) * dt),  # ∫|τ·ω_rel| dt
        "tau_sq_int": float(np.sum(res.tau**2) * dt),  # ∫τ² dt (bakır kaybı vekili)
        "tau_peak_Nm": float(np.max(np.abs(res.tau))),
        "saturation_pct": float(100.0 * np.mean(sat)),
        "compute_mean_us": float(np.mean(res.compute_time) * 1e6) if res.compute_time.size else 0.0,
        "compute_max_us": float(np.max(res.compute_time) * 1e6) if res.compute_time.size else 0.0,
    }


METRIC_LABELS = {
    "fallen": "Düştü mü",
    "theta_rms_deg": "θ RMS [°]",
    "theta_max_deg": "θ maks (mutlak) [°]",
    "theta_settle_s": "θ yerleşme [s]",
    "x_err_rms_m": "Konum hatası RMS [m]",
    "x_err_max_m": "Konum hatası maks [m]",
    "x_err_final_m": "Son konum hatası [m]",
    "x_settle_s": "Konum yerleşme [s]",
    "x_overshoot_m": "Konum aşımı [m]",
    "v_err_rms_mps": "Hız hatası RMS [m/s]",
    "energy_J": "Mekanik enerji [J]",
    "tau_sq_int": "∫τ² dt [N²m²s]",
    "tau_peak_Nm": "Tepe tork [N·m]",
    "saturation_pct": "Doygunluk [%]",
    "compute_mean_us": "Hesaplama ort. [µs]",
    "compute_max_us": "Hesaplama maks [µs]",
}
