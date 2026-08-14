"""Lumped-parameter thermal network and temperature-dependent parameter drift model."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ThermalParameters:
    """Thermal capacities, thermal resistances, and temperature coefficients."""

    C_th_winding: float = 45.0  # Stator winding thermal capacitance [J/K]
    C_th_magnet: float = 120.0  # Rotor magnet thermal capacitance [J/K]
    R_th_winding_case: float = 1.2  # Thermal resistance winding-to-housing [K/W]
    R_th_case_ambient: float = 2.5  # Thermal resistance housing-to-ambient [K/W]
    R_th_magnet_ambient: float = 4.0  # Thermal resistance rotor-to-ambient [K/W]
    alpha_cu: float = 0.00393  # Copper resistivity temperature coefficient [1/K]
    alpha_pm: float = -0.0012  # NdFeB PM reversible flux temperature coefficient [1/K]
    T_ambient: float = 25.0  # Ambient baseline temperature [deg C]


@dataclass
class ThermalState:
    """Instantaneous temperatures and thermal power losses."""

    T_winding: float = 25.0  # Stator winding temperature [deg C]
    T_magnet: float = 25.0  # Rotor permanent magnet temperature [deg C]
    P_copper: float = 0.0  # Joule dissipation loss [W]
    P_iron: float = 0.0  # Stator core Eddy & hysteresis loss [W]
    R_s_hot: float = 0.45  # Hot stator phase resistance [Ohm]
    lambda_m_hot: float = 0.085  # Thermally derated PM flux linkage [Wb]


class MotorThermalModel:
    """Simulates 2-node lumped-parameter thermal dynamics and temperature-induced param drift."""

    def __init__(
        self, R_s_nominal: float = 0.45, lambda_m_nominal: float = 0.085, params: ThermalParameters | None = None
    ) -> None:
        self.p = params or ThermalParameters()
        self.R_s0 = R_s_nominal
        self.lambda_m0 = lambda_m_nominal
        self.state = ThermalState(
            T_winding=self.p.T_ambient,
            T_magnet=self.p.T_ambient,
            R_s_hot=self.R_s0,
            lambda_m_hot=self.lambda_m0,
        )

    def step(self, i_d: float, i_q: float, omega_e: float, dt: float) -> ThermalState:
        """Advance thermal model state."""
        # 1. Copper loss: P_cu = 1.5 * R_s_hot * (i_d^2 + i_q^2)
        P_cu = float(1.5 * self.state.R_s_hot * (i_d**2 + i_q**2))

        # 2. Iron loss approximation
        P_fe = float(0.002 * abs(omega_e) + 0.00005 * (omega_e**2))

        # 3. Winding thermal derivative: dT_w/dt = (P_cu - (T_w - T_amb)/R_th) / C_th
        dT_w = (P_cu - (self.state.T_winding - self.p.T_ambient) / self.p.R_th_winding_case) / self.p.C_th_winding

        # 4. Magnet thermal derivative (rotor eddy losses and convection)
        P_pm_loss = 0.05 * P_fe
        dT_m = (P_pm_loss - (self.state.T_magnet - self.p.T_ambient) / self.p.R_th_magnet_ambient) / self.p.C_th_magnet

        # Euler integration
        T_w_next = self.state.T_winding + dT_w * dt
        T_m_next = self.state.T_magnet + dT_m * dt

        # Update temperature-dependent physical parameters
        delta_Tw = T_w_next - self.p.T_ambient
        delta_Tm = T_m_next - self.p.T_ambient

        R_s_hot = self.R_s0 * (1.0 + self.p.alpha_cu * delta_Tw)
        lambda_m_hot = self.lambda_m0 * max(0.2, (1.0 + self.p.alpha_pm * delta_Tm))

        self.state = ThermalState(
            T_winding=T_w_next,
            T_magnet=T_m_next,
            P_copper=P_cu,
            P_iron=P_fe,
            R_s_hot=R_s_hot,
            lambda_m_hot=lambda_m_hot,
        )
        return self.state
