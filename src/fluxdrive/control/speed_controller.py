"""Cascaded outer-loop speed controller generating torque current reference iq*."""

from __future__ import annotations

import numpy as np

from fluxdrive.control.pi_controller import PIController
from fluxdrive.physics.pmsm import PMSMParameters


class SpeedController:
    """Regulates mechanical speed and commands torque-producing current iq*."""

    def __init__(
        self,
        params: PMSMParameters | None = None,
        bandwidth_hz: float = 30.0,
    ) -> None:
        self.p = params or PMSMParameters()
        self.bandwidth_rad_s = 2.0 * np.pi * bandwidth_hz

        # Symmetrical optimum or pole placement for speed loop:
        # Kp_w = (J * omega_bw) / (1.5 * p * lambda_m), Ki_w = Kp_w * (omega_bw / 5)
        torque_constant = 1.5 * self.p.pole_pairs * self.p.lambda_m
        kp_w = (self.p.J * self.bandwidth_rad_s) / max(1e-4, torque_constant)
        ki_w = kp_w * (self.bandwidth_rad_s / 4.0)

        self.pi_w = PIController(kp=kp_w, ki=ki_w, output_min=-self.p.I_max, output_max=self.p.I_max)

    def reset(self) -> None:
        self.pi_w.reset()

    def update(
        self,
        omega_m_ref: float,
        omega_m_meas: float,
        dt: float,
        id_ref: float = 0.0,
    ) -> float:
        """Compute q-axis reference current iq* ensuring total current magnitude sqrt(id^2 + iq^2) <= I_max."""
        # Available current for q-axis after d-axis allocation
        i_q_max = float(np.sqrt(max(0.0, self.p.I_max**2 - id_ref**2)))
        self.pi_w.output_min = -i_q_max
        self.pi_w.output_max = i_q_max

        iq_ref = self.pi_w.update(omega_m_ref, omega_m_meas, dt)
        return float(iq_ref)
