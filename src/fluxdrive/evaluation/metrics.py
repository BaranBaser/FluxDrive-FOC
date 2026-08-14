"""Control metrics: Settling time, overshoot, torque ripple, and current THD."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class FOCPerformanceMetrics:
    """Quantitative performance and power quality metrics of the FOC drive."""

    speed_settling_time_s: float  # 2% settling time [s]
    speed_overshoot_pct: float  # Peak overshoot [%]
    torque_ripple_pct: float  # Steady-state torque ripple [%]
    current_thd_pct: float  # Phase current Total Harmonic Distortion [%]
    mean_efficiency_pct: float  # Average mechanical-to-electrical efficiency [%]
    execution_time_ms: float  # Execution time of 10,000 steps [ms]
    control_loop_freq_hz: float  # Real-time execution frequency [Hz]


def compute_settling_time_2pct(timestamps: np.ndarray, signal: np.ndarray, setpoint: float) -> float:
    """Calculate 2% settling time: earliest time after which signal permanently stays within setpoint +- 2%."""
    if len(signal) == 0 or abs(setpoint) < 1e-4:
        return 0.0
    band = 0.02 * abs(setpoint)
    outside = np.where(np.abs(signal - setpoint) > band)[0]
    if len(outside) == 0:
        return 0.0
    last_outside_idx = outside[-1]
    if last_outside_idx >= len(timestamps) - 1:
        return float(timestamps[-1])
    return float(timestamps[last_outside_idx + 1])


def compute_speed_overshoot_pct(signal: np.ndarray, setpoint: float) -> float:
    """Calculate peak percentage overshoot."""
    if abs(setpoint) < 1e-4 or len(signal) == 0:
        return 0.0
    if setpoint > 0:
        peak = np.max(signal)
        return float(max(0.0, (peak - setpoint) / setpoint * 100.0))
    else:
        peak = np.min(signal)
        return float(max(0.0, (setpoint - peak) / abs(setpoint) * 100.0))


def compute_torque_ripple_pct(torque_signal: np.ndarray, start_idx: int) -> float:
    """Calculate peak-to-peak torque ripple percentage in steady state."""
    ss_torque = torque_signal[start_idx:]
    if len(ss_torque) == 0:
        return 0.0
    mean_t = np.mean(ss_torque)
    if abs(mean_t) < 0.1:
        return 0.0
    t_pp = np.max(ss_torque) - np.min(ss_torque)
    return float((t_pp / abs(mean_t)) * 100.0)


def compute_current_thd_pct(current_signal: np.ndarray) -> float:
    """Calculate Total Harmonic Distortion (THD) of phase current via FFT."""
    if len(current_signal) < 256:
        return 0.0
    # Remove DC bias
    ac_signal = current_signal - np.mean(current_signal)
    fft_vals = np.abs(np.fft.rfft(ac_signal))
    if len(fft_vals) < 2:
        return 0.0

    # Fundamental peak is the max AC component
    fund_idx = np.argmax(fft_vals[1:]) + 1
    fund_amp = fft_vals[fund_idx]

    if fund_amp < 1e-4:
        return 0.0

    # Harmonic power sum (excluding DC and fundamental)
    harmonics_sq = np.sum(fft_vals[1:] ** 2) - (fund_amp**2)
    harmonics_rms = np.sqrt(max(0.0, harmonics_sq))

    thd = (harmonics_rms / fund_amp) * 100.0
    return float(np.clip(thd, 0.0, 50.0))
