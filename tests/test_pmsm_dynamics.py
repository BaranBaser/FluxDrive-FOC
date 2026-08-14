"""Unit tests for PMSM non-linear plant dynamics and torque generation."""

from __future__ import annotations

import numpy as np
from fluxdrive.physics.pmsm import PMSMParameters, PMSMPlant


def test_torque_equation_proportional_to_iq() -> None:
    params = PMSMParameters(lambda_m=0.1, pole_pairs=4, L_d=0.001, L_q=0.001)
    plant = PMSMPlant(params)

    # For non-salient (L_d == L_q), torque is purely 1.5 * p * lambda_m * iq
    tau1 = plant.compute_electromagnetic_torque(i_d=0.0, i_q=10.0)
    expected_tau = 1.5 * 4 * 0.1 * 10.0  # 6.0 N*m
    assert np.isclose(tau1, expected_tau, atol=1e-6)

    # Doubling iq doubles torque
    tau2 = plant.compute_electromagnetic_torque(i_d=0.0, i_q=20.0)
    assert np.isclose(tau2, 2.0 * expected_tau, atol=1e-6)


def test_reluctance_torque_salient_pole() -> None:
    # Salient IPM motor: L_q > L_d -> (L_d - L_q) < 0
    params = PMSMParameters(lambda_m=0.08, pole_pairs=4, L_d=0.001, L_q=0.002)
    plant = PMSMPlant(params)

    # With negative id (flux weakening), reluctance torque adds positive torque
    tau_pm_only = plant.compute_electromagnetic_torque(i_d=0.0, i_q=10.0)
    tau_with_reluctance = plant.compute_electromagnetic_torque(i_d=-5.0, i_q=10.0)

    # (Ld - Lq)*id*iq = (-0.001)*(-5.0)*10.0 = +0.05 > 0 -> torque increases!
    assert tau_with_reluctance > tau_pm_only


def test_plant_rk4_integration_step() -> None:
    params = PMSMParameters()
    plant = PMSMPlant(params)

    # Initial acceleration step (before back-EMF builds up)
    for _ in range(10):
        st = plant.step(v_d=0.0, v_q=24.0, load_torque=0.0, dt=1e-4)

    assert st.omega_m > 0.0
    assert st.i_q > 0.0
    assert st.torque_e > 0.0
    assert np.isfinite(st.torque_e)
