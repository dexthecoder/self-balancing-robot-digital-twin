"""Robot, motor ve zemin parametreleri (SI birimleri; varsayılan ~1.5 kg, 12 V robot)."""

from __future__ import annotations

from dataclasses import dataclass, field, replace


@dataclass(frozen=True)
class MotorParams:
    """Redüktörlü DC motor (değerler motor milinde, n: dişli oranı)."""

    R: float = 2.5          # armatür direnci [Ω]
    k_t: float = 0.010      # tork sabiti [N·m/A]
    k_e: float = 0.010      # zıt-EMK sabiti [V·s/rad]
    n: float = 30.0         # dişli oranı
    eta: float = 0.85       # dişli verimi
    J_m: float = 5.0e-7     # rotor ataleti [kg·m²]
    b_m: float = 1.0e-3     # dişli/yatak viskoz sürtünmesi (teker milinde) [N·m·s/rad]
    V_bat: float = 12.0     # besleme gerilimi [V]
    i_max: float = 3.0      # sürücü akım sınırı [A]
    encoder_cpr: int = 1320  # teker milinde tur başına sayım (11 PPR × 4 × 30)

    @property
    def J_reflected(self) -> float:
        """Teker miline indirgenmiş rotor ataleti n² J_m [kg·m²]."""
        return self.n**2 * self.J_m

    @property
    def torque_max(self) -> float:
        """Akım sınırından gelen teker başına en büyük tork [N·m]."""
        return self.n * self.k_t * self.eta * self.i_max

    @property
    def no_load_speed(self) -> float:
        """Yüksüz teker hızı [rad/s]."""
        return self.V_bat / (self.k_e * self.n)


@dataclass(frozen=True)
class GroundParams:
    """Zemin / temas parametreleri."""

    name: str = "beton"
    mu: float = 0.8        # statik sürtünme katsayısı (kayma tespiti için)
    c_rr: float = 0.010    # yuvarlanma direnci katsayısı (Coulomb)
    b_g: float = 0.0       # zemine göre viskoz teker sönümü [N·m·s/rad]
    v_eps: float = 0.01    # sign(v) yerine tanh(v/v_eps) yumuşatması [m/s]


GROUNDS: dict[str, GroundParams] = {
    "beton": GroundParams("beton", mu=0.8, c_rr=0.010),
    "parke": GroundParams("parke", mu=0.6, c_rr=0.008),
    "hali": GroundParams("hali", mu=0.7, c_rr=0.040, b_g=2e-3),
    "cim": GroundParams("cim", mu=0.5, c_rr=0.080, b_g=5e-3),
    "buz": GroundParams("buz", mu=0.08, c_rr=0.004),
}


@dataclass(frozen=True)
class RobotParams:
    """İki tekerli robotun fiziksel parametreleri (atalet momentleri gövde KM'sine göre)."""

    # Gövde
    m_b: float = 1.20
    l: float = 0.10
    I_bx: float = 0.0074
    I_by: float = 0.0055
    I_bz: float = 0.0032
    # Tekerler (her biri)
    m_w: float = 0.15
    r: float = 0.040
    I_wa: float = 1.2e-4    # dönme ekseni etrafında (½ m r²)
    I_wd: float = 6.0e-5    # çap ekseni etrafında (¼ m r²)
    d: float = 0.18         # iz genişliği (iki teker arası)
    g: float = 9.81
    motor: MotorParams = field(default_factory=MotorParams)

    # --- Türetilmiş büyüklükler --------------------------------------------
    @property
    def M_total(self) -> float:
        return self.m_b + 2.0 * self.m_w

    @property
    def J_r(self) -> float:
        return self.motor.J_reflected

    @classmethod
    def from_geometry(
        cls,
        body_mass: float = 1.20,
        body_height: float = 0.24,
        body_width: float = 0.16,
        body_depth: float = 0.08,
        com_height: float = 0.10,
        wheel_mass: float = 0.15,
        wheel_radius: float = 0.040,
        track_width: float = 0.18,
        motor: MotorParams | None = None,
    ) -> "RobotParams":
        """Gövdeyi dikdörtgen prizma, tekeri ince disk kabul ederek oluşturur."""
        m, H, W, D = body_mass, body_height, body_width, body_depth
        return cls(
            m_b=m,
            l=com_height,
            I_bx=m * (H**2 + W**2) / 12.0,
            I_by=m * (H**2 + D**2) / 12.0,
            I_bz=m * (W**2 + D**2) / 12.0,
            m_w=wheel_mass,
            r=wheel_radius,
            I_wa=0.5 * wheel_mass * wheel_radius**2,
            I_wd=0.25 * wheel_mass * wheel_radius**2,
            d=track_width,
            motor=motor or MotorParams(),
        )

    def with_payload(
        self,
        mass: float,
        height: float,
        inertia: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> "RobotParams":
        """Gövde eksenine rijit yük ekler; kütle, KM ve atalet paralel eksenle birleştirilir."""
        if mass <= 0.0:
            return self
        m0, mp = self.m_b, mass
        m_new = m0 + mp
        l_new = (m0 * self.l + mp * height) / m_new
        dz0, dzp = self.l - l_new, height - l_new
        return replace(
            self,
            m_b=m_new,
            l=l_new,
            I_bx=self.I_bx + m0 * dz0**2 + inertia[0] + mp * dzp**2,
            I_by=self.I_by + m0 * dz0**2 + inertia[1] + mp * dzp**2,
            I_bz=self.I_bz + inertia[2],
        )

    def as_dict(self) -> dict[str, float]:
        out = {k: getattr(self, k) for k in (
            "m_b", "l", "I_bx", "I_by", "I_bz", "m_w", "r", "I_wa", "I_wd", "d", "g"
        )}
        out["J_r"] = self.J_r
        return out


DEFAULT_PARAMS = RobotParams.from_geometry()
