"""Phase 3 scenarios: acceleration, shift strategy, shift time and differentials."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from brakelab.drivetrain import (
    RACE_CAR_RWD,
    ROAD_CAR_RWD,
    DrivetrainCar,
    DrivetrainResult,
    simulate_acceleration,
)
from brakelab.powertrain import LOCKED_DIFF, LSD, OPEN_DIFF
from brakelab.simulation import kmh
from brakelab.tyre import DRY_ASPHALT, ICE, RACE_SLICK


def race_acceleration() -> DrivetrainResult:
    """Race car, rolling start to 310 km/h, seamless shifts at the default point."""
    return simulate_acceleration(RACE_CAR_RWD, RACE_SLICK, target_speed=kmh(310))


def with_shift_time(car: DrivetrainCar, shift_time: float) -> DrivetrainCar:
    return car.with_(gearbox=replace(car.gearbox, shift_time=shift_time))


def shift_shock(shift_times=(0.25, 0.0)) -> dict[float, DrivetrainResult]:
    """Road car to 120 km/h with a conventional and a seamless gearbox."""
    return {
        st: simulate_acceleration(
            with_shift_time(ROAD_CAR_RWD, st), DRY_ASPHALT, target_speed=kmh(120)
        )
        for st in shift_times
    }


@dataclass
class SweepPoint:
    value: float
    time: float


def upshift_rpm_sweep(rpms=None) -> list[SweepPoint]:
    """Race car: time from 100 to 300 km/h against upshift engine speed."""
    if rpms is None:  # up to just under the 15,000 rpm limiter
        rpms = [*np.arange(10_000, 14_501, 500), 14_700]
    out = []
    for rpm in rpms:
        r = simulate_acceleration(
            RACE_CAR_RWD, RACE_SLICK, target_speed=kmh(310), upshift_rpm=float(rpm)
        )
        out.append(SweepPoint(float(rpm), r.time_between(kmh(100), kmh(300))))
    return out


def shift_time_sweep(times=(0.0, 0.02, 0.05, 0.1, 0.2, 0.3)) -> dict[str, list[SweepPoint]]:
    """Time lost against a seamless gearbox, for both cars."""
    cases = {
        "race car, 100-300 km/h": (RACE_CAR_RWD, RACE_SLICK, kmh(100), kmh(300)),
        "road car, 0-200 km/h": (ROAD_CAR_RWD, DRY_ASPHALT, 3.0, kmh(200)),
    }
    out: dict[str, list[SweepPoint]] = {}
    for label, (car, tyre, v0, v1) in cases.items():
        pts = []
        for st in times:
            r = simulate_acceleration(with_shift_time(car, st), tyre, target_speed=v1 + 1.0)
            pts.append(SweepPoint(st, r.time_between(v0, v1)))
        base = pts[0].time
        out[label] = [SweepPoint(p.value, p.time - base) for p in pts]
    return out


def split_grip_launch() -> dict[str, DrivetrainResult]:
    """Road car launching with the left rear wheel on ice and the right on dry asphalt."""
    return {
        d.name: simulate_acceleration(
            ROAD_CAR_RWD.with_(diff=d), ICE, DRY_ASPHALT, target_speed=kmh(60)
        )
        for d in (OPEN_DIFF, LSD, LOCKED_DIFF)
    }
