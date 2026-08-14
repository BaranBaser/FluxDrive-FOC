"""Drive protection and diagnostic monitors."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class DiagnosticTripStatus:
    """Drive safety and fault trip flags."""

    is_tripped: bool = False
    over_current_trip: bool = False
    over_temperature_trip: bool = False
    phase_imbalance_trip: bool = False
    zero_sequence_current_a: float = 0.0
    trip_reason: str = ""


class DriveDiagnosticsMonitor:
    """Monitors three-phase currents and winding temperatures to trip inverter protection."""

    def __init__(self, i_trip_max: float = 45.0, t_trip_max_c: float = 145.0, imbalance_limit: float = 4.0) -> None:
        self.i_trip_max = i_trip_max
        self.t_trip_max = t_trip_max_c
        self.imbalance_limit = imbalance_limit

    def check(self, ia: float, ib: float, ic: float, t_winding: float) -> DiagnosticTripStatus:
        """Evaluate drive safety constraints."""
        i_peak = max(abs(ia), abs(ib), abs(ic))
        i_zero = abs(ia + ib + ic)

        trip = DiagnosticTripStatus(zero_sequence_current_a=i_zero)

        if i_peak > self.i_trip_max:
            trip.is_tripped = True
            trip.over_current_trip = True
            trip.trip_reason = f"Overcurrent: Peak current {i_peak:.1f}A exceeded {self.i_trip_max:.1f}A"

        if t_winding > self.t_trip_max:
            trip.is_tripped = True
            trip.over_temperature_trip = True
            trip.trip_reason = f"Overtemperature: Winding temp {t_winding:.1f}C exceeded {self.t_trip_max:.1f}C"

        if i_zero > self.imbalance_limit:
            trip.is_tripped = True
            trip.phase_imbalance_trip = True
            trip.trip_reason = (
                f"Phase Imbalance: Zero-sequence current {i_zero:.2f}A exceeded {self.imbalance_limit:.2f}A"
            )

        return trip
