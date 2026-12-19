"""Phase 2 scenarios: brake balance, brake migration and brake temperature."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from brakelab.controllers import PISlipController
from brakelab.simulation import kmh
from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ROAD_CAR_2AXLE,
    PerAxleABS,
    ThresholdBrakingDriver,
    TwoAxleCar,
    TwoAxleResult,
    ideal_brake_balance,
    simulate_two_axle,
)
from brakelab.tyre import DRY_ASPHALT, RACE_SLICK, MagicFormulaTyre

# A generic circuit's braking zones: (entry km/h, exit km/h, seconds until the next).
GENERIC_LAP: tuple[tuple[float, float, float], ...] = (
    (320, 90, 12),
    (290, 130, 8),
    (250, 80, 10),
    (310, 110, 14),
    (270, 160, 6),
    (240, 100, 9),
    (300, 70, 15),
)


def race_driver(car: TwoAxleCar, tyre: MagicFormulaTyre, balance) -> ThresholdBrakingDriver:
    """A driver who brakes at 90% of the tyre's peak slip, leaving a small margin."""
    slip, _ = tyre.peak()
    return ThresholdBrakingDriver(
        balance=balance,
        target_slip=0.9 * slip,
        max_pedal_torque=car.max_brake_torque_front + car.max_brake_torque_rear,
    )


@dataclass
class BalancePoint:
    balance: float
    distance: float
    peak_decel_g: float
    rear_limited: float


def balance_sweep(
    car: TwoAxleCar = RACE_CAR_2AXLE,
    tyre: MagicFormulaTyre = RACE_SLICK,
    v_in_kmh: float = 300.0,
    v_out_kmh: float = 80.0,
    balances: np.ndarray | None = None,
    disc_temp: float = 650.0,
) -> tuple[list[BalancePoint], TwoAxleResult]:
    """Braking distance against fixed brake balance, plus the ideal-migration run."""
    balances = np.round(np.arange(0.48, 0.701, 0.01), 3) if balances is None else balances
    points = []
    for b in balances:
        r = simulate_two_axle(
            car,
            tyre,
            race_driver(car, tyre, float(b)),
            kmh(v_in_kmh),
            kmh(v_out_kmh),
            initial_temps=(disc_temp, disc_temp),
        )
        points.append(BalancePoint(float(b), r.distance, r.peak_decel_g, r.rear_limited_fraction))
    migration = simulate_two_axle(
        car,
        tyre,
        race_driver(car, tyre, lambda v: ideal_brake_balance(car, tyre, v)),
        kmh(v_in_kmh),
        kmh(v_out_kmh),
        initial_temps=(disc_temp, disc_temp),
    )
    return points, migration


@dataclass
class ZoneResult:
    lap: int
    zone: int
    v_in_kmh: float
    v_out_kmh: float
    distance: float
    peak_temp_front: float
    peak_temp_rear: float
    start_time: float
    result: TwoAxleResult


def race_stint(
    laps: int = 3,
    car: TwoAxleCar = RACE_CAR_2AXLE,
    tyre: MagicFormulaTyre = RACE_SLICK,
    balance: float = 0.59,
    start_temp: float = 100.0,
    straight_speed_kmh: float = 230.0,
) -> list[ZoneResult]:
    """Run laps of braking zones from cold brakes. Straights only cool the discs."""
    return _repeat_zones(
        car,
        tyre,
        lambda: race_driver(car, tyre, balance),
        [(lap, zone) for lap in range(laps) for zone in GENERIC_LAP],
        start_temp,
        straight_speed_kmh,
    )


def repeated_road_stops(
    stops: int = 12,
    car: TwoAxleCar = ROAD_CAR_2AXLE,
    tyre: MagicFormulaTyre = DRY_ASPHALT,
    v_in_kmh: float = 160.0,
    v_out_kmh: float = 40.0,
    gap_s: float = 15.0,
    cruise_kmh: float = 100.0,
) -> list[ZoneResult]:
    """Hard ABS stops in a row, as on a track day or a steep descent, to show fade."""

    def system() -> PerAxleABS:
        return PerAxleABS(
            front=PISlipController(feedforward_torque=1000.0),
            rear=PISlipController(feedforward_torque=1000.0),
            driver_demand=car.max_brake_torque_front + car.max_brake_torque_rear,
        )

    zones = [(i, (v_in_kmh, v_out_kmh, gap_s)) for i in range(stops)]
    return _repeat_zones(car, tyre, system, zones, car.thermal_front.ambient, cruise_kmh)


def _repeat_zones(car, tyre, make_system, zones, start_temp, cruise_kmh) -> list[ZoneResult]:
    temps = (start_temp, start_temp)
    clock = 0.0
    out: list[ZoneResult] = []
    counters: dict[int, int] = {}
    for lap, (v_in, v_out, gap) in zones:
        zone = counters.get(lap, 0)
        counters[lap] = zone + 1
        r = simulate_two_axle(car, tyre, make_system(), kmh(v_in), kmh(v_out), initial_temps=temps)
        out.append(
            ZoneResult(
                lap,
                zone,
                v_in,
                v_out,
                r.distance,
                float(r.temp_front.max()),
                float(r.temp_rear.max()),
                clock,
                r,
            )
        )
        clock += r.duration + gap
        temps = (
            car.thermal_front.cool(r.final_temps[0], kmh(cruise_kmh), gap),
            car.thermal_rear.cool(r.final_temps[1], kmh(cruise_kmh), gap),
        )
    return out
