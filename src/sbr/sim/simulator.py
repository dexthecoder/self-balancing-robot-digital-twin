"""İP2 — Simülasyon çekirdeği: RK4 fizik (1 ms), ZOH kontrol (5 ms), gecikmeli sensör ve aktüatör."""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

from ..model.dynamics import N_STATES, STATE_NAMES, TH, Disturbance, SlopeSpec, WIPModel
from ..model.linearize import equilibrium
from ..model.params import DEFAULT_PARAMS, GROUNDS, GroundParams, RobotParams
from .actuators import ActuatorConfig, MotorDrive
from .controllers import Controller, Reference
from .events import DisturbanceSource, Event, disturbance_at
from .sensors import SensorConfig, SensorSuite


def _zero_reference(t: float) -> Reference:
    return Reference()


@dataclass
class Scenario:
    """Tekrarlanabilir bir deneyin tam tanımı."""

    name: str
    description: str = ""
    duration: float = 5.0
    params: RobotParams = DEFAULT_PARAMS
    ground: str | GroundParams = "beton"
    slope: SlopeSpec = 0.0
    x0: dict = field(default_factory=dict)  # STATE_NAMES anahtarlı başlangıç değerleri
    sensors: SensorConfig = field(default_factory=SensorConfig)
    actuator: ActuatorConfig = field(default_factory=ActuatorConfig)
    disturbances: list[DisturbanceSource] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)
    reference: Callable[[float], Reference] = _zero_reference
    settle_from: float = 0.0          # yerleşme süresi bu andan itibaren ölçülür
    fall_angle: float = np.radians(45.0)
    dt_physics: float = 1e-3
    dt_control: float = 5e-3
    seed: int = 0
    tags: dict = field(default_factory=dict)  # tarama etiketleri (ör. {"itme_N": 20})

    def initial_state(self) -> np.ndarray:
        x = np.zeros(N_STATES)
        for k, v in self.x0.items():
            x[STATE_NAMES.index(k)] = v
        return x


@dataclass
class SimResult:
    scenario: Scenario
    controller: str
    data: dict[str, np.ndarray]
    fell: bool
    fall_time: float | None
    events: list[tuple[float, str]]
    wall_time: float

    def __getitem__(self, key: str) -> np.ndarray:
        return self.data[key]

    @property
    def t(self) -> np.ndarray:
        return self.data["t"]

    def metrics(self) -> dict:
        from .metrics import compute_metrics

        return compute_metrics(self)

    def save_npz(self, path: str | Path) -> None:
        np.savez_compressed(path, **self.data)

    def save_csv(self, path: str | Path) -> None:
        cols, header = [], []
        for k, v in self.data.items():
            v = np.asarray(v)
            if v.ndim == 1:
                cols.append(v[:, None])
                header.append(k)
            else:
                cols.append(v)
                header += [f"{k}_{i}" for i in range(v.shape[1])]
        np.savetxt(path, np.hstack(cols), delimiter=",", header=",".join(header),
                   comments="", fmt="%.6g")


class Simulator:
    def __init__(self, scenario: Scenario, controller: Controller) -> None:
        self.sc = scenario
        self.controller = controller
        self.base_params = scenario.params
        ground = GROUNDS[scenario.ground] if isinstance(scenario.ground, str) else scenario.ground
        self.model = WIPModel(scenario.params, ground, scenario.slope)
        self.drive = MotorDrive(scenario.params.motor, scenario.actuator)
        self.n_sub = int(round(scenario.dt_control / scenario.dt_physics))
        if abs(self.n_sub * scenario.dt_physics - scenario.dt_control) > 1e-12:
            raise ValueError("dt_control, dt_physics'in tam katı olmalı.")
        self.n_ctrl = int(round(scenario.duration / scenario.dt_control))
        self.rng = np.random.default_rng(scenario.seed)
        self.sensors = SensorSuite(
            # Senaryo nesnesi tekrar kullanılabilsin diye yapılandırmanın kopyası
            SensorConfig(**vars(scenario.sensors)),
            self.model, scenario.dt_physics, self.n_ctrl * self.n_sub, self.rng,
        )

    def set_params(self, params: RobotParams) -> None:
        self.model.params = params

    # -------------------------------------------------------------- fizik
    def _applied(self, x: np.ndarray, cmd: np.ndarray):
        _, w_rel = self.model.wheel_rates(x)
        tau, V, i = self.drive.apply(cmd, w_rel)
        return tau, V, i, w_rel

    def _f(self, x: np.ndarray, cmd: np.ndarray, dist: Disturbance) -> np.ndarray:
        return self.model.derivative(x, self._applied(x, cmd)[0], dist)

    def _rk4(self, x: np.ndarray, cmd: np.ndarray, dist: Disturbance, h: float) -> np.ndarray:
        k1 = self._f(x, cmd, dist)
        k2 = self._f(x + 0.5 * h * k1, cmd, dist)
        k3 = self._f(x + 0.5 * h * k2, cmd, dist)
        k4 = self._f(x + h * k3, cmd, dist)
        return x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

    # ---------------------------------------------------------- ana döngü
    def run(self) -> SimResult:
        sc, model = self.sc, self.model
        dt, h, n = sc.dt_control, sc.dt_physics, self.n_ctrl
        x = sc.initial_state()
        cmd_active = np.zeros(2)
        queue: deque[tuple[float, np.ndarray]] = deque()
        events = sorted(sc.events, key=lambda e: e.t)
        ev_i = 0
        event_log: list[tuple[float, str]] = []
        for d in sc.disturbances:
            event_log.append((d.t0, d.label()))

        L = _Log(n)
        E_mech = E_elec = 0.0
        slip_steps = 0
        self.controller.reset(dt)
        model.slope = sc.slope
        self.sensors.record(x, model.accelerations(x, np.zeros(2)), model.alpha(x))

        fell, fall_time = False, None
        wall0 = time.perf_counter()
        k = 0
        for k in range(n):
            t = k * dt
            while ev_i < len(events) and events[ev_i].t <= t + 1e-12:
                events[ev_i].apply(self)
                event_log.append((events[ev_i].t, events[ev_i].label()))
                ev_i += 1

            meas = self.sensors.sample(t)
            ref = sc.reference(t)
            c0 = time.perf_counter()
            cmd = np.asarray(self.controller.compute(t, meas, ref), dtype=float).reshape(2)
            ctime = time.perf_counter() - c0
            if not np.all(np.isfinite(cmd)):
                cmd = np.zeros(2)
            queue.append((t + sc.actuator.delay, cmd))

            alpha = model.alpha(x)
            try:
                th_eq = equilibrium(model.params, alpha)[0][TH]
            except ValueError:
                th_eq = np.nan
            L.add(k, t=t, x=x, ref=(ref.s, ref.v, ref.psi, ref.psi_rate), cmd=cmd,
                  alpha=alpha, theta_eq=th_eq, m_b=model.params.m_b,
                  gyro=meas.gyro, accel=meas.accel, enc=meas.encoders,
                  ctrl_time=ctime, E_mech=E_mech, E_elec=E_elec)

            max_ratio = 0.0
            N_min = np.inf
            for j in range(self.n_sub):
                tp = t + j * h
                while queue and queue[0][0] <= tp + 1e-12:
                    cmd_active = queue.popleft()[1]
                dist = disturbance_at(tp, sc.disturbances)
                tau, V, i, w_rel = self._applied(x, cmd_active)
                if j == 0:
                    L.add(k, tau=tau, V=V, i=i)
                E_mech += float(tau @ w_rel) * h
                E_elec += float(np.maximum(V * i, 0.0).sum()) * h
                x = self._rk4(x, cmd_active, dist, h)
                nud = model.accelerations(x, self._applied(x, cmd_active)[0], dist)
                a_now = model.alpha(x)
                self.sensors.record(x, nud, a_now)
                c = model.contact(x, nud, dist)
                max_ratio = max(max_ratio, c.friction_ratio)
                N_min = min(N_min, c.normal_force)
                slip_steps += c.slipping
            F_push = disturbance_at(t, sc.disturbances).push_force
            L.add(k, push=F_push, friction_ratio=max_ratio, normal_force=N_min)

            if not np.all(np.isfinite(x)) or abs(x[TH] - model.alpha(x)) > sc.fall_angle:
                fell, fall_time = True, (k + 1) * dt
                k += 1
                break
        else:
            k = n

        data = L.finish(k)
        data["slip_steps"] = np.array([slip_steps])
        return SimResult(sc, self.controller.name, data, fell, fall_time, event_log,
                         time.perf_counter() - wall0)


class _Log:
    """Önceden ayrılmış diziler; anahtar ilk kullanımda oluşturulur."""

    def __init__(self, n: int) -> None:
        self.n = n
        self.d: dict[str, np.ndarray] = {}

    def add(self, k: int, **vals) -> None:
        for key, v in vals.items():
            v = np.asarray(v, dtype=float)
            if key not in self.d:
                self.d[key] = np.full((self.n,) + v.shape, np.nan)
            self.d[key][k] = v

    def finish(self, k: int) -> dict[str, np.ndarray]:
        return {key: v[:k] for key, v in self.d.items()}


def simulate(scenario: Scenario, controller: Controller) -> SimResult:
    return Simulator(scenario, controller).run()

