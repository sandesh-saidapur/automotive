"""BrakeLab: a braking and drivetrain digital twin."""

from brakelab.controllers import NoABS, PISlipController, RuleBasedABS
from brakelab.simulation import SimConfig, SimResult, simulate
from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ROAD_CAR_2AXLE,
    PerAxleABS,
    ThresholdBrakingDriver,
    TwoAxleCar,
    ideal_brake_balance,
    simulate_two_axle,
)
from brakelab.tyre import RACE_SLICK, SURFACES, MagicFormulaTyre
from brakelab.vehicle import RACE_CAR, ROAD_CAR, QuarterCar

__version__ = "0.3.0"

__all__ = [
    "MagicFormulaTyre",
    "NoABS",
    "PerAxleABS",
    "PISlipController",
    "QuarterCar",
    "RACE_CAR",
    "RACE_CAR_2AXLE",
    "RACE_SLICK",
    "ROAD_CAR",
    "ROAD_CAR_2AXLE",
    "RuleBasedABS",
    "SURFACES",
    "SimConfig",
    "SimResult",
    "ThresholdBrakingDriver",
    "TwoAxleCar",
    "ideal_brake_balance",
    "simulate",
    "simulate_two_axle",
]
