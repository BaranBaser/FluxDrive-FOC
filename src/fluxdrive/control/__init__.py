"""Control algorithms and current/speed regulators."""

from fluxdrive.control.current_controller import CurrentController
from fluxdrive.control.field_weakening import FieldWeakeningController
from fluxdrive.control.pi_controller import PIController, PIParameters
from fluxdrive.control.speed_controller import SpeedController

__all__ = [
    "CurrentController",
    "FieldWeakeningController",
    "PIController",
    "PIParameters",
    "SpeedController",
]
