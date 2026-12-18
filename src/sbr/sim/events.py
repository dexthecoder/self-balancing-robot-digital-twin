"""İP2 — Bozucular (zaman aralığında etkin kuvvet/tork) ve olaylar (t anında parametre değişimi)."""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Callable, Union

import numpy as np

from ..model.dynamics import Disturbance
from ..model.params import GROUNDS, GroundParams

if TYPE_CHECKING:
    from .simulator import Simulator


# ------------------------------------------------------------- bozucular
@dataclass(frozen=True)
class Push:
    """Gövdeye t0'dan itibaren `duration` süre yatay itme (force > 0: ileri)."""

    t0: float
    force: float
    duration: float = 0.1
    height: float = 0.15

    def active(self, t: float) -> bool:
        return self.t0 <= t < self.t0 + self.duration

    def label(self) -> str:
        return f"itme {self.force:+.0f} N × {self.duration * 1e3:.0f} ms"


@dataclass(frozen=True)
class PitchTorquePulse:
    t0: float
    torque: float
    duration: float = 0.1

    def active(self, t: float) -> bool:
        return self.t0 <= t < self.t0 + self.duration

    def label(self) -> str:
        return f"yunuslama torku {self.torque:+.2f} N·m"


@dataclass(frozen=True)
class YawTorquePulse:
    t0: float
    torque: float
    duration: float = 0.1

    def active(self, t: float) -> bool:
        return self.t0 <= t < self.t0 + self.duration

    def label(self) -> str:
        return f"sapma torku {self.torque:+.2f} N·m"


DisturbanceSource = Union[Push, PitchTorquePulse, YawTorquePulse]


def disturbance_at(t: float, sources: list[DisturbanceSource]) -> Disturbance:
    """t anındaki toplam bozucu (itme yüksekliği: kuvvet ağırlıklı ortalama)."""
    F = M = Mz = 0.0
    Fh = 0.0
    for d in sources:
        if not d.active(t):
            continue
        if isinstance(d, Push):
            F += d.force
            Fh += d.force * d.height
        elif isinstance(d, PitchTorquePulse):
            M += d.torque
        elif isinstance(d, YawTorquePulse):
            Mz += d.torque
    h = Fh / F if F != 0.0 else 0.15
    return Disturbance(push_force=F, push_height=h, pitch_torque=M, yaw_torque=Mz)


# ---------------------------------------------------------------- olaylar
class Event:
    t: float

    def apply(self, sim: "Simulator") -> None:  # pragma: no cover - arayüz
        raise NotImplementedError

    def label(self) -> str:
        return type(self).__name__


@dataclass
class SetSlope(Event):
    """Zemin eğimini değiştirir (sabit [rad] ya da α(X) fonksiyonu)."""

    t: float
    slope: Union[float, Callable[[float], float]]

    def apply(self, sim: "Simulator") -> None:
        sim.model.slope = self.slope

    def label(self) -> str:
        if callable(self.slope):
            return "eğim profili"
        return f"eğim {np.degrees(self.slope):+.1f}°"


@dataclass
class SetPayload(Event):
    """Gövdeye yük ekler/kaldırır. mass=0 → yük yok (temel parametreler)."""

    t: float
    mass: float
    height: float = 0.20

    def apply(self, sim: "Simulator") -> None:
        sim.set_params(sim.base_params.with_payload(self.mass, self.height))

    def label(self) -> str:
        if self.mass <= 0:
            return "yük kaldırıldı"
        return f"yük +{self.mass:.2f} kg @ {self.height * 100:.0f} cm"


@dataclass
class SetGround(Event):
    t: float
    ground: Union[str, GroundParams]

    def apply(self, sim: "Simulator") -> None:
        sim.model.ground = GROUNDS[self.ground] if isinstance(self.ground, str) else self.ground

    def label(self) -> str:
        name = self.ground if isinstance(self.ground, str) else self.ground.name
        return f"zemin → {name}"


@dataclass
class SetSensorDelay(Event):
    t: float
    imu_delay: float | None = None
    encoder_delay: float | None = None

    def apply(self, sim: "Simulator") -> None:
        cfg = sim.sensors.cfg
        if self.imu_delay is not None:
            cfg.imu_delay = self.imu_delay
        if self.encoder_delay is not None:
            cfg.encoder_delay = self.encoder_delay

    def label(self) -> str:
        return f"sensör gecikmesi → {1e3 * (self.imu_delay or 0):.0f} ms"


@dataclass
class SetMotor(Event):
    """Motor parametrelerini değiştirir (ör. batarya gerilimi düşmesi)."""

    t: float
    changes: dict

    def apply(self, sim: "Simulator") -> None:
        motor = replace(sim.base_params.motor, **self.changes)
        sim.base_params = replace(sim.base_params, motor=motor)
        sim.set_params(replace(sim.model.params, motor=motor))
        sim.drive.m = motor

    def label(self) -> str:
        return "motor: " + ", ".join(f"{k}={v}" for k, v in self.changes.items())


def ramp_slope(x_start: float, x_end: float, angle: float, blend: float = 0.1
               ) -> Callable[[float], float]:
    """X ∈ [x_start, x_end] aralığında `angle` eğimli rampa; kenarlar yumuşatılmış."""

    def alpha(X: float) -> float:
        up = 0.5 * (1 + np.tanh((X - x_start) / (0.25 * blend)))
        down = 0.5 * (1 + np.tanh((X - x_end) / (0.25 * blend)))
        return angle * (up - down)

    return alpha
