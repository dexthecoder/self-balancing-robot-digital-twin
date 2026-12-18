"""İP2 — Deney metrikleri (README §8)."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from ..model.dynamics import PSI, S, SD, TH

if TYPE_CHECKING:
    from .simulator import SimResult


def settling_time(t: np.ndarray, err: np.ndarray, band: float, t_from: float = 0.0,
                  hold: float = 0.0) -> float:
    """|err| ≤ band koşulunun t_from'dan sonra kalıcı olarak sağlandığı ilk an
    (t_from'a göre). Hiç yerleşmezse NaN."""
    m = t >= t_from
    tt, ee = t[m], np.abs(err[m])
    if tt.size == 0:
        return np.nan
    outside = np.nonzero(ee > band)[0]
    if outside.size == 0:
        return 0.0
    last = outside[-1]
    if last == tt.size - 1 or tt[-1] - tt[last] < hold:
        return np.nan
    return float(tt[last + 1] - t_from)


def compute_metrics(res: "SimResult", tilt_band_deg: float = 1.0) -> dict:
    d, sc = res.data, res.scenario
    t = d["t"]
    x = d["x"]
    if t.size == 0:
        return {"dustu": True}
    tilt_err = x[:, TH] - np.nan_to_num(d["theta_eq"], nan=0.0)
    ref = d["ref"]
    pos_err = x[:, S] - ref[:, 0]
    vel_err = x[:, SD] - ref[:, 1]
    yaw_err = (x[:, PSI] - ref[:, 2] + np.pi) % (2 * np.pi) - np.pi
    dt = sc.dt_control
    tau = d["tau"]
    out = {
        "senaryo": sc.name,
        "kontrolcu": res.controller,
        "dustu": res.fell,
        "dusme_ani_s": res.fall_time if res.fell else np.nan,
        "egim_rms_deg": float(np.degrees(np.sqrt(np.mean(tilt_err**2)))),
        "egim_max_deg": float(np.degrees(np.max(np.abs(tilt_err)))),
        "yerlesme_s": np.nan if res.fell else settling_time(
            t, np.degrees(tilt_err), tilt_band_deg, sc.settle_from, hold=0.5),
        "konum_rms_m": float(np.sqrt(np.mean(pos_err**2))),
        "konum_son_hata_m": float(pos_err[-1]),
        "hiz_rms_mps": float(np.sqrt(np.mean(vel_err**2))),
        "sapma_rms_deg": float(np.degrees(np.sqrt(np.mean(yaw_err**2)))),
        "tork_max_Nm": float(np.max(np.abs(tau))),
        "tork_rms_Nm": float(np.sqrt(np.mean(tau**2))),
        "enerji_mek_J": float(d["E_mech"][-1]),
        "enerji_elek_J": float(d["E_elec"][-1]),
        "kayma_orani_max": float(np.max(d["friction_ratio"])),
        "kayma_suresi_s": float(d["slip_steps"][0] * sc.dt_physics),
        "kontrol_sure_ort_us": float(1e6 * np.mean(d["ctrl_time"])),
        "kontrol_sure_max_us": float(1e6 * np.max(d["ctrl_time"])),
        "sim_suresi_s": res.wall_time,
        "gercek_zaman_orani": float(t[-1] + dt) / max(res.wall_time, 1e-9),
    }
    out.update({f"etiket_{k}": v for k, v in sc.tags.items()})
    return out
