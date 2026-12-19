"""Phase 2b scenarios: braking while turning."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from brakelab.controllers import NoABS, PISlipController
from brakelab.planar import (
    RACE_CAR_PLANAR,
    ROAD_CAR_PLANAR,
    ConstantPedal,
    PlanarCar,
    PlanarResult,
    simulate_planar,
)
from brakelab.simulation import kmh
from brakelab.two_axle import PerAxleABS
from brakelab.tyre import RACE_SLICK_COMBINED, ROAD_WET_COMBINED, CombinedSlipTyre


def brake_and_swerve(
    car: PlanarCar = ROAD_CAR_PLANAR,
    tyre: CombinedSlipTyre = ROAD_WET_COMBINED,
    speed_kmh: float = 100.0,
    steer_deg: float = 1.5,
    steer_at: float = 0.3,
) -> dict[str, PlanarResult]:
    """Emergency stop, then steer to avoid an obstacle, with three brake systems.

    * **No ABS:** the wheels lock, and a locked tyre has no grip left for turning.
    * **ABS, production style:** the rear axle is held at a lower slip than the front
      (as electronic brake-force distribution does), keeping rear grip for stability.
    * **ABS, same slip front and rear:** forward load transfer leaves the rear with too
      little lateral grip, and the car spins.
    """
    demand = car.body.max_brake_torque_front + car.body.max_brake_torque_rear

    def steering(t: float) -> float:
        return 0.0 if t < steer_at else math.radians(steer_deg)

    systems = {
        "No ABS (wheels lock)": PerAxleABS(NoABS(), NoABS(), demand),
        "ABS, rear held at lower slip": PerAxleABS(
            PISlipController(target_slip=0.08, feedforward_torque=800.0),
            PISlipController(target_slip=0.04, feedforward_torque=300.0),
            demand,
        ),
        "ABS, same slip front and rear": PerAxleABS(
            PISlipController(target_slip=0.08, feedforward_torque=800.0),
            PISlipController(target_slip=0.08, feedforward_torque=300.0),
            demand,
        ),
    }
    out = {}
    for label, system in systems.items():
        system.name = label
        out[label] = simulate_planar(car, tyre, system, kmh(speed_kmh), steering)
    return out


@dataclass
class StabilityMap:
    balances: np.ndarray
    pedal_fractions: np.ndarray
    max_sideslip: np.ndarray  # shape (len(pedal_fractions), len(balances)), degrees
    speed_kmh: float
    lateral_g: float


def trail_braking_map(
    car: PlanarCar = RACE_CAR_PLANAR,
    tyre: CombinedSlipTyre = RACE_SLICK_COMBINED,
    speed_kmh: float = 200.0,
    steer_deg: float = 1.5,
    balances: np.ndarray | None = None,
    pedal_fractions: np.ndarray | None = None,
    settle: float = 1.5,
    brake_time: float = 2.5,
) -> StabilityMap:
    """Settle into a steady corner, then brake with a fixed pedal and balance.

    No ABS and no driver correction, as on an F1 car. Each cell records the largest
    body slip angle reached. Above about 15 degrees the car has spun.
    """
    balances = np.round(np.arange(0.50, 0.701, 0.02), 3) if balances is None else balances
    if pedal_fractions is None:
        pedal_fractions = np.round(np.arange(0.2, 1.001, 0.1), 2)
    full = car.body.max_brake_torque_front + car.body.max_brake_torque_rear
    grid = np.zeros((len(pedal_fractions), len(balances)))
    lat_g = 0.0
    for i, f in enumerate(pedal_fractions):
        for j, b in enumerate(balances):
            r = simulate_planar(
                car,
                tyre,
                ConstantPedal(float(f) * full, float(b), start_time=settle),
                kmh(speed_kmh),
                lambda t: math.radians(steer_deg),
                hold_speed_until=settle,
                duration=settle + brake_time,
            )
            grid[i, j] = r.max_sideslip_deg
            settled = r.t <= settle
            lat_g = float(r.lat_accel[settled][-1] / 9.81)
    return StabilityMap(balances, pedal_fractions, grid, speed_kmh, lat_g)
