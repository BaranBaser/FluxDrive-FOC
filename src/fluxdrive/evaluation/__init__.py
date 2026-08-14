"""Performance metrics and benchmark orchestrators."""

from fluxdrive.evaluation.benchmark import run_foc_benchmark
from fluxdrive.evaluation.metrics import (
    FOCPerformanceMetrics,
    compute_current_thd_pct,
    compute_settling_time_2pct,
    compute_speed_overshoot_pct,
    compute_torque_ripple_pct,
)

__all__ = [
    "FOCPerformanceMetrics",
    "compute_current_thd_pct",
    "compute_settling_time_2pct",
    "compute_speed_overshoot_pct",
    "compute_torque_ripple_pct",
    "run_foc_benchmark",
]
