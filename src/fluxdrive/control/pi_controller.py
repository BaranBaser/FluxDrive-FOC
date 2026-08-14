"""Discrete Proportional-Integral (PI) Controller with Anti-Windup Clamping."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIParameters:
    """Proportional and Integral controller gains and saturation boundaries."""

    Kp: float = 1.0
    Ki: float = 50.0
    output_min: float = -100.0
    output_max: float = 100.0


class PIController:
    """Discrete-time PI controller with anti-windup clamping to prevent integrator runaway."""

    def __init__(self, kp: float, ki: float, output_min: float = -100.0, output_max: float = 100.0) -> None:
        self.kp = kp
        self.ki = ki
        self.output_min = output_min
        self.output_max = output_max
        self.integrator = 0.0
        self.last_error = 0.0
        self.is_saturated = False

    def reset(self) -> None:
        """Reset integrator state."""
        self.integrator = 0.0
        self.last_error = 0.0
        self.is_saturated = False

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Compute PI control effort with conditional anti-windup clamping."""
        error = setpoint - measurement
        self.last_error = error

        # Proportional term
        p_term = self.kp * error

        # Unclamped output
        u_unsat = p_term + self.integrator

        # Saturated output
        u_sat = max(self.output_min, min(self.output_max, u_unsat))

        # Check saturation
        self.is_saturated = u_sat != u_unsat

        # Anti-windup conditional integration: only accumulate if not saturated OR error drives away from rail
        if not self.is_saturated or (error * (u_unsat - u_sat) < 0.0):
            self.integrator += self.ki * error * dt

        # Bound integrator itself within saturation limits
        self.integrator = max(self.output_min, min(self.output_max, self.integrator))

        return u_sat
