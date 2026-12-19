"""Robotun fiziksel parametreleri.

Nominal değerler; iki adet 25 mm redüktörlü DC motor, 80 mm çaplı teker ve
yaklaşık 20 cm yüksekliğinde bir gövdeye sahip küçük bir eğitim robotunu
temsil eder. Bu değerler kontrolcü tasarımında kullanılan *nominal modeldir*;
"gerçek" (simüle edilen) robot ise bu değerlerden sapabilir (yük, sürtünme,
motor dinamiği vb.). Bu ayrım Digital Twin çalışmasının (İP6) temelidir.
"""

from __future__ import annotations

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class RobotParams:
    # --- Gövde (sarkaç) ---
    M: float = 1.20  # gövde kütlesi [kg]
    l: float = 0.12  # teker ekseni ile gövde kütle merkezi arası mesafe [m]
    J_b: float = 5.0e-3  # gövdenin kendi KM'si etrafında pitch atalet momenti [kg m^2]

    # --- Tekerler (iki teker toplamı) ---
    m_w: float = 0.10  # toplam teker kütlesi [kg]
    r: float = 0.040  # teker yarıçapı [m]
    J_w: float = 8.0e-5  # toplam teker atalet momenti (eksen etrafında) [kg m^2]

    g: float = 9.81  # yerçekimi ivmesi [m/s^2]

    # --- Sürtünme ---
    b_m: float = 2.0e-3  # motor/şanzıman viskoz sürtünmesi (göreli açısal hız) [N m s/rad]
    b_r: float = 0.05  # zemin yuvarlanma viskoz sürtünmesi [N s/m]
    c_r: float = 0.0  # Coulomb yuvarlanma sürtünmesi [N] (nominal modelde yok)

    # --- Aktüatör ---
    tau_max: float = 0.50  # iki motorun toplam tork sınırı (stall) [N m]
    omega_max: float = 40.0  # motor boşta hızı (teker-gövde göreli) [rad/s]
    motor_tc: float = 0.0  # motor tork tepki zaman sabiti [s] (0: ideal)

    # ------------------------------------------------------------------ #
    def with_payload(self, m_p: float, h_p: float) -> "RobotParams":
        """Gövdeye, teker ekseninden h_p yükseklikte noktasal m_p kütlesi ekler.

        Yeni kütle merkezi ve paralel eksen teoremiyle yeni atalet momenti
        hesaplanır. Yük değişimi senaryosu (D4) bu fonksiyonu kullanır.
        """
        if m_p == 0.0:
            return self
        M_new = self.M + m_p
        l_new = (self.M * self.l + m_p * h_p) / M_new
        J_new = self.J_b + self.M * (self.l - l_new) ** 2 + m_p * (h_p - l_new) ** 2
        return replace(self, M=M_new, l=l_new, J_b=J_new)

    def replace(self, **changes) -> "RobotParams":
        """dataclasses.replace kısayolu (ör. p.replace(b_r=0.1))."""
        return replace(self, **changes)


NOMINAL = RobotParams()

# "Gerçek robot" yerine geçen tesis (İP6/İP7). Kontrolcüler ve Digital Twin bu
# değerleri BİLMEZ; nominal modelden sapmalar, üretim toleransları ve
# modellenmemiş etkiler olarak bilinçli seçilmiştir:
#   +%10 gövde kütlesi, 1 cm daha yüksek kütle merkezi, +%20 atalet,
#   %50 daha fazla motor sürtünmesi, %40 daha fazla yuvarlanma sürtünmesi,
#   0.15 N Coulomb sürtünmesi, 12 ms motor tork gecikmesi, %5 düşük boşta hız.
REAL_ROBOT = RobotParams(
    M=1.32,
    l=0.13,
    J_b=6.0e-3,
    b_m=3.0e-3,
    b_r=0.07,
    c_r=0.15,
    motor_tc=0.012,
    omega_max=38.0,
)
