"""Unit and invariant tests for Space Vector PWM duty cycles and sector calculations."""

from __future__ import annotations

import numpy as np
from fluxdrive.modulation.svpwm import SVPWMGenerator


def test_svpwm_duty_cycle_bounds_invariant() -> None:
    """Invariant: All three PWM duty cycles da, db, dc must lie strictly within [0.0, 1.0]."""
    svpwm = SVPWMGenerator(v_dc=48.0)

    # Sweep complex alpha-beta plane
    voltages = np.linspace(-50.0, 50.0, 30)
    for va in voltages:
        for vb in voltages:
            out = svpwm.compute(va, vb)
            assert 0.0 <= out.duty_a <= 1.0
            assert 0.0 <= out.duty_b <= 1.0
            assert 0.0 <= out.duty_c <= 1.0
            assert 1 <= out.sector <= 6


def test_svpwm_zero_voltage_centers_at_half_duty() -> None:
    """Invariant: At zero commanded voltage (v_alpha=0, v_beta=0), all duties are exactly 0.5."""
    svpwm = SVPWMGenerator(v_dc=48.0)
    out = svpwm.compute(0.0, 0.0)

    assert np.isclose(out.duty_a, 0.5, atol=1e-6)
    assert np.isclose(out.duty_b, 0.5, atol=1e-6)
    assert np.isclose(out.duty_c, 0.5, atol=1e-6)
