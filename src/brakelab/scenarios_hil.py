"""Phase 7 scenarios: back-to-back check and fault injection with the C controller."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from brakelab.bbw import Transient, blend_transient
from brakelab.hil import (
    ID_DEMAND,
    HilResult,
    corrupt_frames,
    drop_frames,
    freeze_frames,
    run_hil,
)
from brakelab.laptime import RACE_LAP_CAR, LapResult, simulate_lap
from brakelab.scenarios_lap import braking_zone_window


def _zone() -> tuple[LapResult, np.ndarray]:
    res = simulate_lap(RACE_LAP_CAR)
    return res, braking_zone_window(res)


@dataclass
class BackToBack:
    c: HilResult
    python: Transient
    max_regen_diff: float  # N
    max_caliper_diff: float  # N
    peak_rear: float  # N, for scale


def back_to_back() -> BackToBack:
    """The C controller over CAN against the Python reference controller (phase 5)."""
    res, window = _zone()
    c = run_hil(res, window)
    py = blend_transient(res, window, regen_trims=True, dt=0.001)
    n = min(c.t.size, py.t.size)
    return BackToBack(
        c,
        py,
        float(np.max(np.abs(c.regen[:n] - py.regen[:n]))),
        float(np.max(np.abs(c.caliper[:n] - py.friction_rear[:n]))),
        float(c.rear_target.max()),
    )


FAULT_NAMES = (
    "lost demand frames",
    "corrupted demand frames",
    "frozen sender",
    "caliper loses pressure",
)


@dataclass
class FaultCase:
    name: str
    with_safety: HilResult
    without_safety: HilResult
    start: float

    def _ms(self, t: float | None) -> float | None:
        return None if t is None else (t - self.start) * 1000

    @property
    def degraded_after_ms(self) -> float | None:
        return self._ms(self.with_safety.first_time_in(2))

    @property
    def safe_after_ms(self) -> float | None:
        return self._ms(self.with_safety.first_time_in(3))


def fault_cases(burst: float = 0.1) -> list[FaultCase]:
    """Each fault 0.3 s into hard braking, with the ECU's safety mechanisms on and off."""
    res, window = _zone()
    nominal = run_hil(res, window)
    on = nominal.t[nominal.total > 0.3 * nominal.total.max()]
    a = float(on[0] + 0.3)
    setups = {
        "lost demand frames": {"injectors": lambda: [drop_frames(ID_DEMAND, a, 1e9)]},
        "corrupted demand frames": {"injectors": lambda: [corrupt_frames(ID_DEMAND, a, a + burst)]},
        "frozen sender": {"injectors": lambda: [freeze_frames(ID_DEMAND, a)]},
        "caliper loses pressure": {"caliper_fault_at": a},
    }
    cases = []
    for name in FAULT_NAMES:
        kw = dict(setups[name])
        runs = []
        for safety in (True, False):
            args = {k: (v() if callable(v) else v) for k, v in kw.items()}
            runs.append(
                run_hil(res, window, label=name, safety=safety, fault_window=(a, a + burst), **args)
            )
        cases.append(FaultCase(name, runs[0], runs[1], a))
    return cases
