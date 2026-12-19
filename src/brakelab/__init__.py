"""BrakeLab: a braking and drivetrain digital twin."""

from brakelab.controllers import NoABS, PISlipController, RuleBasedABS
from brakelab.simulation import SimConfig, SimResult, simulate
from brakelab.tyre import SURFACES, MagicFormulaTyre
from brakelab.vehicle import RACE_CAR, ROAD_CAR, QuarterCar

__version__ = "0.1.0"

__all__ = [
    "MagicFormulaTyre",
    "NoABS",
    "PISlipController",
    "QuarterCar",
    "RACE_CAR",
    "ROAD_CAR",
    "RuleBasedABS",
    "SURFACES",
    "SimConfig",
    "SimResult",
    "simulate",
]
