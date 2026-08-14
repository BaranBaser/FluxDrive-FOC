"""Unit and invariant tests for PI controllers, anti-windup clamping, and current regulation."""

from __future__ import annotations

import numpy as np
from fluxdrive.control.current_controller import CurrentController
from fluxdrive.control.pi_controller import PIController
from fluxdrive.physics.pmsm import PMSMParameters


def test_pi_anti_windup_clamping_invariant() -> None:
    """Invariant: Persistent large setpoint error must NOT cause unbounded integrator windup."""
    pi = PIController(kp=1.0, ki=100.0, output_min=-10.0, output_max=10.0)

    # Large step error for 1000 steps
    for _ in range(1000):
        out = pi.update(setpoint=100.0, measurement=0.0, dt=0.01)

    assert out == 10.0
    # Integrator must be clamped to output_max
    assert pi.integrator <= 10.0
    assert pi.is_saturated is True

    # Immediate step reversal should immediately leave rail without lag
    out_rev = pi.update(setpoint=-100.0, measurement=0.0, dt=0.01)
    assert out_rev < 10.0


def test_current_controller_voltage_circle_limiter() -> None:
    """Invariant: Output voltage magnitude sqrt(vd^2 + vq^2) must never exceed V_dc / sqrt(3)."""
    params = PMSMParameters(V_dc=48.0)
    curr_ctrl = CurrentController(params)
    v_max = 48.0 / np.sqrt(3.0)  # ~27.71 V

    # Demand massive current step that saturates voltages
    vd, vq = curr_ctrl.update(id_ref=0.0, iq_ref=100.0, id_meas=0.0, iq_meas=0.0, omega_e=200.0, dt=1e-4)

    v_mag = np.sqrt(vd**2 + vq**2)
    assert v_mag <= (v_max + 1e-4)
