"""Unit tests for fault injection engine and drive protection trips."""

from __future__ import annotations

from fluxdrive.faults.diagnostics import DriveDiagnosticsMonitor
from fluxdrive.faults.fault_engine import FaultConfig, MotorFaultEngine, MotorFaultType


def test_phase_loss_fault_injection() -> None:
    cfg = FaultConfig(fault_type=MotorFaultType.PHASE_LOSS_A, start_time_s=0.1, duration_s=0.2)
    engine = MotorFaultEngine(cfg)

    # Before fault: unaffected
    ia, ib, ic = engine.apply_current_faults(0.05, 10.0, -5.0, -5.0)
    assert ia == 10.0

    # During fault: Phase A forced to zero
    ia_f, ib_f, ic_f = engine.apply_current_faults(0.15, 10.0, -5.0, -5.0)
    assert ia_f == 0.0


def test_overcurrent_protection_trip() -> None:
    diag = DriveDiagnosticsMonitor(i_trip_max=40.0)

    # Normal current
    trip_ok = diag.check(ia=15.0, ib=-10.0, ic=-5.0, t_winding=60.0)
    assert trip_ok.is_tripped is False

    # Overcurrent fault (50A peak)
    trip_fault = diag.check(ia=50.0, ib=-25.0, ic=-25.0, t_winding=60.0)
    assert trip_fault.is_tripped is True
    assert trip_fault.over_current_trip is True
