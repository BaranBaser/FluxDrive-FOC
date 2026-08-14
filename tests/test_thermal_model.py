"""Unit tests for thermal network, copper losses, and temperature derating."""

from __future__ import annotations

from fluxdrive.physics.thermal import MotorThermalModel, ThermalParameters


def test_thermal_joule_heating_and_resistance_drift() -> None:
    params = ThermalParameters(T_ambient=25.0)
    thermal = MotorThermalModel(R_s_nominal=0.45, lambda_m_nominal=0.085, params=params)

    # Sustained high current generates copper loss
    for _ in range(1000):
        st = thermal.step(i_d=0.0, i_q=20.0, omega_e=100.0, dt=0.01)

    assert st.T_winding > 25.0
    assert st.P_copper > 0.0
    # Hot resistance must increase due to positive copper temperature coefficient
    assert st.R_s_hot > 0.45
    # PM flux linkage decreases slightly at high temperature
    assert st.lambda_m_hot < 0.085
