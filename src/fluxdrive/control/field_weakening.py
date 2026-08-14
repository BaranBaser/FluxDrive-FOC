"""High-speed field weakening (flux weakening) controller."""

from __future__ import annotations

import numpy as np

from fluxdrive.control.pi_controller import PIController
from fluxdrive.physics.pmsm import PMSMParameters


class FieldWeakeningController:
    """Injects negative direct-axis current (id* < 0) when commanded voltage exceeds inverter capability."""

    def __init__(
        self,
        params: PMSMParameters | None = None,
        voltage_margin: float = 0.95,
    ) -> None:
        self.p = params or PMSMParameters()
        self.v_max = float(self.p.V_dc / np.sqrt(3.0))
        self.v_threshold = self.v_max * voltage_margin

        # PI controller that increases negative id as voltage exceeds threshold
        self.pi_fw = PIController(kp=0.5, ki=20.0, output_min=-self.p.I_max * 0.8, output_max=0.0)

    def reset(self) -> None:
        self.pi_fw.reset()

    def update(self, v_d: float, v_q: float, dt: float) -> float:
        """Compute direct-axis reference current id* (always <= 0)."""
        v_mag = float(np.sqrt(v_d**2 + v_q**2))
        voltage_error = self.v_threshold - v_mag

        # If v_mag > v_threshold -> error < 0 -> output becomes negative
        id_ref = self.pi_fw.update(0.0, -voltage_error, dt)
        return min(0.0, float(id_ref))
