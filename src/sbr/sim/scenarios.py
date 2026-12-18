"""İP2 — D1–D6 deney senaryoları, ör. make_scenario("D3", force=12); SWEEPS taranan değerler."""

from __future__ import annotations

from dataclasses import replace
from typing import Callable

import numpy as np

from ..model.params import DEFAULT_PARAMS
from .controllers import Reference
from .events import Push, SetGround, SetPayload, YawTorquePulse, ramp_slope
from .sensors import SensorConfig
from .simulator import Scenario


# ------------------------------------------------------ hareket profili
class MotionProfile:
    """Bekle / ilerle / dön parçalarından, yamuk hız profilli hareket referansı."""

    def __init__(self, segments: list[tuple], dt: float = 1e-3) -> None:
        t, s, v, psi, w = [0.0], [0.0], [0.0], [0.0], [0.0]
        for seg in segments:
            kind = seg[0]
            if kind == "wait":
                nsteps = int(round(seg[1] / dt))
                for _ in range(nsteps):
                    t.append(t[-1] + dt); s.append(s[-1]); v.append(0.0)
                    psi.append(psi[-1]); w.append(0.0)
            elif kind in ("move", "turn"):
                dist, vmax, amax = seg[1], seg[2], seg[3]
                prof = self._trapezoid(abs(dist), vmax, amax, dt) * np.sign(dist)
                for vel in prof:
                    t.append(t[-1] + dt)
                    if kind == "move":
                        s.append(s[-1] + vel * dt); v.append(vel)
                        psi.append(psi[-1]); w.append(0.0)
                    else:
                        psi.append(psi[-1] + vel * dt); w.append(vel)
                        s.append(s[-1]); v.append(0.0)
            else:
                raise ValueError(kind)
        self.t, self.s, self.v = np.array(t), np.array(s), np.array(v)
        self.psi, self.w = np.array(psi), np.array(w)

    @staticmethod
    def _trapezoid(D: float, vmax: float, amax: float, dt: float) -> np.ndarray:
        if D <= 0:
            return np.zeros(0)
        t_acc = vmax / amax
        if amax * t_acc**2 >= D:  # üçgen profil
            t_acc = np.sqrt(D / amax)
            vmax = amax * t_acc
            t_flat = 0.0
        else:
            t_flat = (D - amax * t_acc**2) / vmax
        T = 2 * t_acc + t_flat
        tt = np.arange(0.0, T, dt) + 0.5 * dt
        vel = np.minimum.reduce([amax * tt, np.full_like(tt, vmax), amax * (T - tt)])
        return vel * D / (vel.sum() * dt)  # sayısal yuvarlamayı düzelt

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def __call__(self, t: float) -> Reference:
        return Reference(
            s=float(np.interp(t, self.t, self.s)),
            v=float(np.interp(t, self.t, self.v)),
            psi=float(np.interp(t, self.t, self.psi)),
            psi_rate=float(np.interp(t, self.t, self.w)),
        )


# -------------------------------------------------------------- senaryolar
def d1_initial_balance(theta0_deg: float = 10.0, duration: float = 5.0) -> Scenario:
    return Scenario(
        name="D1_baslangic_dengelenme",
        description=f"Robot {theta0_deg:g}° eğik başlar, dengelenmesi beklenir.",
        duration=duration,
        x0={"theta": np.radians(theta0_deg)},
        tags={"theta0_deg": theta0_deg},
    )


def d2_tracking(distance: float = 1.5, v_max: float = 0.4, a_max: float = 0.5,
                turn_deg: float = 90.0, return_distance: float = 1.0) -> Scenario:
    prof = MotionProfile([
        ("wait", 1.0),
        ("move", distance, v_max, a_max),
        ("wait", 0.5),
        ("turn", np.radians(turn_deg), 1.5, 3.0),
        ("wait", 0.5),
        ("move", return_distance, v_max, a_max),
        ("wait", 2.0),
    ])
    return Scenario(
        name="D2_hiz_konum_takibi",
        description=f"{distance} m ilerle (v_max={v_max} m/s), {turn_deg:g}° dön, "
                    f"{return_distance} m ilerle.",
        duration=prof.duration,
        reference=prof,
        settle_from=prof.duration - 2.0,
        tags={"v_max": v_max},
    )


def d3_push(force: float = 8.0, duration: float = 0.1, height: float = 0.20,
            t0: float = 1.0, yaw_kick: float = 0.0) -> Scenario:
    dist = [Push(t0, force, duration, height), Push(t0 + 5.0, -force, duration, height)]
    if yaw_kick:
        dist.append(YawTorquePulse(t0 + 2.5, yaw_kick, 0.1))
    return Scenario(
        name="D3_itme_toparlanma",
        description=f"t={t0:g} s'de {force:g} N × {duration * 1e3:.0f} ms ileri, "
                    f"t={t0 + 5:g} s'de aynı büyüklükte geri itme.",
        duration=t0 + 10.0,
        disturbances=dist,
        settle_from=t0 + 5.0,
        tags={"force_N": force},
    )


def d4_payload(mass: float = 0.8, height: float = 0.25, push: float = 10.0) -> Scenario:
    return Scenario(
        name="D4_yuk_degisimi",
        description=f"t=1 s'de {mass:g} kg yük ({height * 100:.0f} cm) eklenir, t=3 s'de "
                    f"{push:g} N itme, t=5 s'de yük kaldırılır. Kontrolcü nominal modelle "
                    "tasarlandığı için model uyumsuzluğu oluşur.",
        duration=7.0,
        events=[SetPayload(1.0, mass, height), SetPayload(5.0, 0.0)],
        disturbances=[Push(3.0, push, 0.1, 0.2)] if push else [],
        settle_from=5.0,
        tags={"mass_kg": mass, "height_m": height},
    )


def d5_terrain(slope_deg: float = 8.0, ground: str = "hali", speed: float = 0.3,
               distance: float = 2.5) -> Scenario:
    prof = MotionProfile([("wait", 1.0), ("move", distance, speed, 0.4), ("wait", 6.0)])
    t_ground = 1.0 + 0.6 * distance / speed  # yolun ~%60'ında zemin değişir
    return Scenario(
        name="D5_zemin_degisimi",
        description=f"{speed} m/s ile ilerlerken X∈[0.6, 1.6] m'de {slope_deg:g}° rampa; "
                    f"t≈{t_ground:.1f} s'de zemin → {ground}.",
        duration=prof.duration,
        slope=ramp_slope(0.6, 1.6, np.radians(slope_deg)),
        events=[SetGround(t_ground, ground)],
        reference=prof,
        tags={"slope_deg": slope_deg, "ground": ground},
    )


def d6_sensing_delay(delay_ms: float = 10.0, noise_scale: float = 1.0,
                     gyro_bias: float = 0.0, push: float = 10.0) -> Scenario:
    sens = SensorConfig(
        imu_delay=delay_ms * 1e-3,
        encoder_delay=delay_ms * 1e-3,
        gyro_noise=0.002 * noise_scale,
        accel_noise=0.05 * noise_scale,
        gyro_bias=gyro_bias,
        state_noise=np.array([1e-4, 2e-3, 1e-3, 5e-3, 5e-3, 5e-3, 0, 0]) * noise_scale,
    )
    return Scenario(
        name="D6_algilama_gecikmesi",
        description=f"Algılama gecikmesi {delay_ms:g} ms, gürültü ×{noise_scale:g}; "
                    f"t=1.5 s'de {push:g} N itme.",
        duration=8.0,
        x0={"theta": np.radians(3.0)},
        sensors=sens,
        disturbances=[Push(1.5, push, 0.1, 0.2)] if push else [],
        settle_from=1.5,
        tags={"delay_ms": delay_ms, "noise_scale": noise_scale},
    )


def open_loop(theta0_deg: float = 2.0) -> Scenario:
    return Scenario(
        name="ACIK_cevrim_dusme",
        description="Kontrolsüz robot: doğrusallaştırmadaki kararsız kutbun gösterimi.",
        duration=2.0,
        x0={"theta": np.radians(theta0_deg)},
        tags={"theta0_deg": theta0_deg},
    )


SCENARIOS: dict[str, Callable[..., Scenario]] = {
    "D1": d1_initial_balance,
    "D2": d2_tracking,
    "D3": d3_push,
    "D4": d4_payload,
    "D5": d5_terrain,
    "D6": d6_sensing_delay,
    "ACIK": open_loop,
}

# Parametre taramaları: senaryo → (parametre adı, değerler)
SWEEPS: dict[str, tuple[str, list]] = {
    "D1": ("theta0_deg", [5, 10, 15, 20, 25]),
    "D2": ("v_max", [0.2, 0.4, 0.6, 0.8]),
    "D3": ("force", [4, 8, 10, 12, 16]),
    "D4": ("mass", [0.0, 0.5, 1.0, 1.5, 2.0]),
    "D5": ("slope_deg", [0, 5, 10, 15]),
    "D6": ("delay_ms", [0, 5, 10, 15, 20, 30]),
}


def make_scenario(name: str, **kwargs) -> Scenario:
    key = name.upper().split("_")[0]
    if key not in SCENARIOS:
        raise KeyError(f"Bilinmeyen senaryo '{name}'. Seçenekler: {', '.join(SCENARIOS)}")
    return SCENARIOS[key](**kwargs)


def with_params(sc: Scenario, **changes) -> Scenario:
    """Senaryonun robot parametrelerini değiştirir, ör. with_params(sc, l=0.15)."""
    return replace(sc, params=replace(sc.params, **changes))


__all__ = ["MotionProfile", "SCENARIOS", "SWEEPS", "make_scenario", "with_params",
           "DEFAULT_PARAMS"]
