"""Motor drive fault injection engine."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class MotorFaultType(str, Enum):
    """Canonical motor drive electrical and thermal fault modes."""

    NONE = "NONE"
    PHASE_LOSS_A = "PHASE_LOSS_A"
    CURRENT_SENSOR_BIAS = "CURRENT_SENSOR_BIAS"
    THERMAL_OVERHEAT = "THERMAL_OVERHEAT"
    DEMAGNETIZATION = "DEMAGNETIZATION"
    DC_BUS_SAG = "DC_BUS_SAG"
    LOAD_SHOCK = "LOAD_SHOCK"


@dataclass
class FaultConfig:
    """Configuration for injecting scheduled motor faults."""

    fault_type: MotorFaultType = MotorFaultType.NONE
    start_time_s: float = 0.5
    duration_s: float = 0.2
    intensity: float = 1.0


class MotorFaultEngine:
    """Injects electrical, thermal, and sensor faults into the simulation loop."""

    def __init__(self, config: FaultConfig | None = None) -> None:
        self.cfg = config or FaultConfig()

    def is_active(self, t: float) -> bool:
        if self.cfg.fault_type == MotorFaultType.NONE:
            return False
        return self.cfg.start_time_s <= t < (self.cfg.start_time_s + self.cfg.duration_s)

    def apply_current_faults(self, t: float, ia: float, ib: float, ic: float) -> tuple[float, float, float]:
        """Apply phase disconnection or sensor bias."""
        if not self.is_active(t):
            return ia, ib, ic

        if self.cfg.fault_type == MotorFaultType.PHASE_LOSS_A:
            return 0.0, ib, -ib  # Open phase A forces ib = -ic
        elif self.cfg.fault_type == MotorFaultType.CURRENT_SENSOR_BIAS:
            return ia + 3.0 * self.cfg.intensity, ib, ic

        return ia, ib, ic

    def apply_load_faults(self, t: float, nominal_load: float) -> float:
        """Apply severe mechanical load shock."""
        if self.is_active(t) and self.cfg.fault_type == MotorFaultType.LOAD_SHOCK:
            return nominal_load * 3.5 * self.cfg.intensity
        return nominal_load
