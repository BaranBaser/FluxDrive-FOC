"""Space Vector Pulse Width Modulation (SVPWM) generator and sector calculator."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class SVPWMSwitchingTimes:
    """Three-phase duty cycles and vector dwell times."""

    duty_a: float = 0.5  # Phase A PWM duty cycle [0.0, 1.0]
    duty_b: float = 0.5  # Phase B PWM duty cycle [0.0, 1.0]
    duty_c: float = 0.5  # Phase C PWM duty cycle [0.0, 1.0]
    sector: int = 1  # Space vector hexagon sector [1..6]
    t1: float = 0.0  # First active vector dwell time fraction
    t2: float = 0.0  # Second active vector dwell time fraction
    t0: float = 1.0  # Zero vector dwell time fraction (V0/V7)


class SVPWMGenerator:
    """Calculates Space Vector PWM switching sequences and active vector dwell times."""

    def __init__(self, v_dc: float = 48.0) -> None:
        self.v_dc = v_dc

    def compute(self, v_alpha: float, v_beta: float) -> SVPWMSwitchingTimes:
        """Calculate three-phase symmetrical PWM duty cycles from stationary frame voltages."""
        # Normalize voltages to DC-link base: u = v / V_dc
        u_alpha = v_alpha / max(1.0, self.v_dc)
        u_beta = v_beta / max(1.0, self.v_dc)

        # Three-phase projection voltages
        v_a = u_alpha
        v_b = -0.5 * u_alpha + (np.sqrt(3.0) / 2.0) * u_beta
        v_c = -0.5 * u_alpha - (np.sqrt(3.0) / 2.0) * u_beta

        # Determine sector in complex alpha-beta plane
        angle = np.arctan2(u_beta, u_alpha)
        if angle < 0:
            angle += 2.0 * np.pi
        sector = int(angle // (np.pi / 3.0)) + 1
        sector = max(1, min(6, sector))

        # Symmetrical Center-Aligned Space Vector Modulation via min/max zero-sequence injection
        v_max = max(v_a, v_b, v_c)
        v_min = min(v_a, v_b, v_c)
        v_zero = -0.5 * (v_max + v_min)

        # Modulation duty cycles centered at 0.5
        da = 0.5 + (v_a + v_zero)
        db = 0.5 + (v_b + v_zero)
        dc = 0.5 + (v_c + v_zero)

        # Clamp to [0.0, 1.0]
        da = float(np.clip(da, 0.0, 1.0))
        db = float(np.clip(db, 0.0, 1.0))
        dc = float(np.clip(dc, 0.0, 1.0))

        # Approximate active dwell times
        t_active = max(0.0, min(1.0, float(np.sqrt(u_alpha**2 + u_beta**2) * np.sqrt(3.0))))
        t0 = 1.0 - t_active

        return SVPWMSwitchingTimes(
            duty_a=da,
            duty_b=db,
            duty_c=dc,
            sector=sector,
            t1=t_active * 0.5,
            t2=t_active * 0.5,
            t0=t0,
        )
