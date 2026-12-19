"""Phase 4 scenarios: lap time, gearing, shift time and engine braking."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from brakelab.laptime import (
    GENERIC_CIRCUIT,
    RACE_LAP_CAR,
    LapCar,
    LapResult,
    Track,
    optimise_gearing,
    simulate_lap,
)


def base_lap(lc: LapCar = RACE_LAP_CAR, track: Track = GENERIC_CIRCUIT) -> LapResult:
    return simulate_lap(lc, track)


def shift_time_lap_cost(times=(0.0, 0.02, 0.05, 0.1, 0.2)) -> list[tuple[float, float]]:
    """Lap time lost against a seamless gearbox for each torque-gap length."""
    base = None
    out = []
    for st in times:
        lc = RACE_LAP_CAR.with_gearbox(replace(RACE_LAP_CAR.car.gearbox, shift_time=st))
        t = simulate_lap(lc).lap_time
        base = t if base is None else base
        out.append((st, t - base))
    return out


@dataclass
class BrakingSplit:
    """How the rear axle's share of braking is covered in the braking zones."""

    balance: float
    rear_force: np.ndarray  # N, rear axle share of tyre braking force
    engine: np.ndarray  # N, engine braking
    braking: np.ndarray  # mask of braking samples

    @property
    def mean_engine_share(self) -> float:
        b = self.braking
        return float(np.sum(self.engine[b]) / np.sum(self.rear_force[b]))

    @property
    def peak_engine_share(self) -> float:
        """Largest share while still braking hard (rear force above 40% of its maximum)."""
        b = self.braking & (self.rear_force > 0.4 * self.rear_force.max())
        return float(np.max(self.engine[b] / self.rear_force[b]))


def rear_braking_split(res: LapResult, lc: LapCar = RACE_LAP_CAR, balance: float = 0.58):
    """Split rear braking into engine braking and what the friction brakes must add.

    Total tyre braking force is ``m |ax| - drag``; the rear axle carries
    ``(1 - balance)`` of it. Engine braking from the gear the car is in arrives at
    the rear wheels for free, so a brake-by-wire system has to take exactly that much
    away from the rear friction brake to keep the balance where the driver set it.
    """
    body = lc.car.body
    braking = res.ax < -0.5
    tyre_force = np.where(
        braking, body.mass * -res.ax - np.array([body.drag(v) for v in res.v]), 0.0
    )
    rear = (1 - balance) * np.maximum(tyre_force, 0.0)
    return BrakingSplit(balance, rear, np.minimum(res.engine_brake, rear), braking)


def downshift_sweep(rpms=(11_000, 12_500, 14_000)) -> list[tuple[float, float, float]]:
    """Mean and peak engine-braking share of rear braking against downshift rpm."""
    out = []
    for rpm in rpms:
        lc = replace(RACE_LAP_CAR, downshift_rpm=float(rpm))
        split = rear_braking_split(simulate_lap(lc), lc)
        out.append((float(rpm), split.mean_engine_share, split.peak_engine_share))
    return out


def gearing_study():
    return optimise_gearing()


def braking_zone_window(res: LapResult, before: float = 450.0, after: float = 80.0):
    """Indices around the slowest corner (the hairpin)."""
    i_min = int(np.argmin(res.v))
    s = res.track.s
    return (s > s[i_min] - before) & (s < s[i_min] + after)
