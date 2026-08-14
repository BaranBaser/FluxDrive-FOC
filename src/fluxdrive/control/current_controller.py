"""Synchronous dq-frame current controllers with decoupling feedforward and voltage circle limiting."""

from __future__ import annotations

import numpy as np

from fluxdrive.control.pi_controller import PIController
from fluxdrive.physics.pmsm import PMSMParameters


class CurrentController:
    """Regulates d-axis (flux) and q-axis (torque) currents and enforces DC-link voltage circle constraints."""

    def __init__(
        self,
        params: PMSMParameters | None = None,
        bandwidth_hz: float = 500.0,
    ) -> None:
        self.p = params or PMSMParameters()
        self.bandwidth_rad_s = 2.0 * np.pi * bandwidth_hz

        # Loop shaping PI gains based on plant parameters: Kp = omega_bw * L, Ki = omega_bw * R
        kp_d = self.bandwidth_rad_s * self.p.L_d
        ki_d = self.bandwidth_rad_s * self.p.R_s
        kp_q = self.bandwidth_rad_s * self.p.L_q
        ki_q = self.bandwidth_rad_s * self.p.R_s

        # Maximum available phase voltage magnitude under SVPWM: V_max = V_dc / sqrt(3)
        self.v_max = float(self.p.V_dc / np.sqrt(3.0))

        self.pi_d = PIController(kp=kp_d, ki=ki_d, output_min=-self.v_max, output_max=self.v_max)
        self.pi_q = PIController(kp=kp_q, ki=ki_q, output_min=-self.v_max, output_max=self.v_max)

    def reset(self) -> None:
        self.pi_d.reset()
        self.pi_q.reset()

    def update(
        self,
        id_ref: float,
        iq_ref: float,
        id_meas: float,
        iq_meas: float,
        omega_e: float,
        dt: float,
    ) -> tuple[float, float]:
        """Compute decoupled dq voltage commands: [v_d*, v_q*]."""
        # 1. Feedback PI terms
        u_d_pi = self.pi_d.update(id_ref, id_meas, dt)
        u_q_pi = self.pi_q.update(iq_ref, iq_meas, dt)

        # 2. Feedforward decoupling compensation
        v_d_decouple = -omega_e * self.p.L_q * iq_meas
        v_q_decouple = omega_e * self.p.L_d * id_meas + omega_e * self.p.lambda_m

        v_d_unconstrained = u_d_pi + v_d_decouple
        v_q_unconstrained = u_q_pi + v_q_decouple

        # 3. Voltage Circle Limiter (Space Vector Inverter Hexagon Inscribed Circle)
        v_mag = float(np.sqrt(v_d_unconstrained**2 + v_q_unconstrained**2))
        if v_mag > self.v_max and v_mag > 1e-6:
            scale = self.v_max / v_mag
            v_d_out = v_d_unconstrained * scale
            v_q_out = v_q_unconstrained * scale
        else:
            v_d_out = v_d_unconstrained
            v_q_out = v_q_unconstrained

        return float(v_d_out), float(v_q_out)
