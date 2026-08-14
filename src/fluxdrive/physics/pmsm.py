"""Permanent Magnet Synchronous Motor (PMSM) non-linear dq-axis dynamic plant model."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class PMSMParameters:
    """Electrical and mechanical parameters for a high-performance PMSM motor."""

    R_s: float = 0.45  # Stator phase resistance [Ohm]
    L_d: float = 0.0012  # d-axis synchronous inductance [H]
    L_q: float = 0.0015  # q-axis synchronous inductance [H] (Salient IPM)
    lambda_m: float = 0.085  # PM flux linkage [Wb] (V*s)
    pole_pairs: int = 4  # Number of magnetic pole pairs p
    J: float = 0.00045  # Rotor moment of inertia [kg*m^2]
    B: float = 0.00012  # Viscous friction coefficient [N*m*s/rad]
    V_dc: float = 48.0  # DC-link inverter bus voltage [V]
    I_max: float = 35.0  # Peak current limit [A]
    T_max: float = 12.0  # Peak torque limit [N*m]


@dataclass
class PMSMState:
    """Instantaneous electrical and mechanical state of the PMSM motor."""

    i_d: float = 0.0  # d-axis direct current [A]
    i_q: float = 0.0  # q-axis quadrature torque current [A]
    omega_m: float = 0.0  # Mechanical rotor angular velocity [rad/s]
    theta_m: float = 0.0  # Mechanical rotor angle [rad]
    omega_e: float = 0.0  # Electrical angular velocity [rad/s]
    theta_e: float = 0.0  # Electrical rotor angle [rad]
    torque_e: float = 0.0  # Electromagnetic torque [N*m]
    i_phase_a: float = 0.0  # Instantaneous phase A current [A]
    i_phase_b: float = 0.0  # Instantaneous phase B current [A]
    i_phase_c: float = 0.0  # Instantaneous phase C current [A]


class PMSMPlant:
    """Non-linear continuous-time PMSM motor model with Runge-Kutta 4th-order numerical integration."""

    def __init__(self, params: PMSMParameters | None = None) -> None:
        self.p = params or PMSMParameters()
        self.state = PMSMState()

    def compute_electromagnetic_torque(self, i_d: float, i_q: float, lambda_m: float | None = None) -> float:
        """Calculate generated torque: tau_e = 1.5 * p * [lambda_m * i_q + (L_d - L_q) * i_d * i_q]."""
        flux = lambda_m if lambda_m is not None else self.p.lambda_m
        return float(1.5 * self.p.pole_pairs * (flux * i_q + (self.p.L_d - self.p.L_q) * i_d * i_q))

    def derivatives(
        self, i_d: float, i_q: float, omega_m: float, v_d: float, v_q: float, load_torque: float
    ) -> tuple[float, float, float]:
        """Compute state derivatives: [di_d/dt, di_q/dt, domega_m/dt]."""
        omega_e = self.p.pole_pairs * omega_m

        # Electrical dq derivatives
        did_dt = (v_d - self.p.R_s * i_d + omega_e * self.p.L_q * i_q) / self.p.L_d
        diq_dt = (v_q - self.p.R_s * i_q - omega_e * self.p.L_d * i_d - omega_e * self.p.lambda_m) / self.p.L_q

        # Mechanical rotor dynamics
        tau_e = self.compute_electromagnetic_torque(i_d, i_q)
        domega_m_dt = (tau_e - load_torque - self.p.B * omega_m) / self.p.J

        return did_dt, diq_dt, domega_m_dt

    def step(self, v_d: float, v_q: float, load_torque: float, dt: float) -> PMSMState:
        """Advance the motor state using 4th-order Runge-Kutta (RK4) numerical integration."""
        id0, iq0, wm0 = self.state.i_d, self.state.i_q, self.state.omega_m

        # k1
        k1_id, k1_iq, k1_wm = self.derivatives(id0, iq0, wm0, v_d, v_q, load_torque)

        # k2
        k2_id, k2_iq, k2_wm = self.derivatives(
            id0 + 0.5 * dt * k1_id,
            iq0 + 0.5 * dt * k1_iq,
            wm0 + 0.5 * dt * k1_wm,
            v_d,
            v_q,
            load_torque,
        )

        # k3
        k3_id, k3_iq, k3_wm = self.derivatives(
            id0 + 0.5 * dt * k2_id,
            iq0 + 0.5 * dt * k2_iq,
            wm0 + 0.5 * dt * k2_wm,
            v_d,
            v_q,
            load_torque,
        )

        # k4
        k4_id, k4_iq, k4_wm = self.derivatives(
            id0 + dt * k3_id,
            iq0 + dt * k3_iq,
            wm0 + dt * k3_wm,
            v_d,
            v_q,
            load_torque,
        )

        # Integrate states
        id_next = id0 + (dt / 6.0) * (k1_id + 2.0 * k2_id + 2.0 * k3_id + k4_id)
        iq_next = iq0 + (dt / 6.0) * (k1_iq + 2.0 * k2_iq + 2.0 * k3_iq + k4_iq)
        wm_next = wm0 + (dt / 6.0) * (k1_wm + 2.0 * k2_wm + 2.0 * k3_wm + k4_wm)

        # Angle integration
        thetam_next = (self.state.theta_m + wm_next * dt) % (2.0 * np.pi)
        thetae_next = (thetam_next * self.p.pole_pairs) % (2.0 * np.pi)
        omegae_next = wm_next * self.p.pole_pairs

        # Phase currents via Inverse Park & Clarke
        from fluxdrive.physics.transforms import inv_clarke_transform, inv_park_transform

        ialpha, ibeta = inv_park_transform(id_next, iq_next, thetae_next)
        ia, ib, ic = inv_clarke_transform(ialpha, ibeta)

        self.state = PMSMState(
            i_d=id_next,
            i_q=iq_next,
            omega_m=wm_next,
            theta_m=thetam_next,
            omega_e=omegae_next,
            theta_e=thetae_next,
            torque_e=self.compute_electromagnetic_torque(id_next, iq_next),
            i_phase_a=ia,
            i_phase_b=ib,
            i_phase_c=ic,
        )
        return self.state
