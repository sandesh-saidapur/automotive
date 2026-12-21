"""Phase 5 scenarios: brake-by-wire, regeneration limits and rear disc temperature."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from brakelab.bbw import (
    NO_RECOVERY,
    RULES_2014,
    RULES_2026,
    LapBlend,
    Transient,
    blend_lap,
    blend_transient,
    disc_temperatures,
)
from brakelab.laptime import GENERIC_CIRCUIT, RACE_LAP_CAR, LapResult, Track, simulate_lap
from brakelab.scenarios_lap import braking_zone_window
from brakelab.thermal import CARBON_REAR
from brakelab.tracks import BATHURST

ALL_RULES = (NO_RECOVERY, RULES_2014, RULES_2026)


@dataclass
class BlendRow:
    track: str
    rules: str
    system: str
    harvested_mj: float
    regen_share: float  # share of rear braking energy
    friction_share: float
    max_balance_shift: float  # percentage points rearwards
    rear_overload: float  # peak rear force above grip, share of grip
    disc_mean: float  # rear disc, deg C, after warm-up laps
    disc_max: float


def blend_rows(tracks: tuple[Track, ...] = (GENERIC_CIRCUIT, BATHURST), laps: int = 5):
    """Every track x recovery rules x brake system, with rear disc temperatures."""
    rows = []
    for track in tracks:
        res = simulate_lap(RACE_LAP_CAR, track)
        for rules in ALL_RULES:
            for bbw in (False, True):
                b = blend_lap(res, rules=rules, brake_by_wire=bbw)
                temps = disc_temperatures(b, CARBON_REAR, laps=laps)[-len(b.time) :]
                split = b.rear_energy_split
                rows.append(
                    BlendRow(
                        track.name,
                        rules.name,
                        b.system,
                        b.harvested / 1e6,
                        split["regen"],
                        split["friction"],
                        b.max_balance_shift,
                        b.rear_overload,
                        float(temps.mean()),
                        float(temps.max()),
                    )
                )
    return rows


def hairpin_blends(
    res: LapResult | None = None,
) -> tuple[LapResult, np.ndarray, LapBlend, LapBlend]:
    """Conventional and brake-by-wire blends (2026 rules) for the hairpin zone plot."""
    res = res or simulate_lap(RACE_LAP_CAR)
    window = braking_zone_window(res)
    conv = blend_lap(res, rules=RULES_2026, brake_by_wire=False)
    bbw = blend_lap(res, rules=RULES_2026, brake_by_wire=True)
    return res, window, conv, bbw


def transient_study(
    caliper_taus=(0.01, 0.03, 0.06),
) -> tuple[dict[str, Transient], list[tuple[float, float, float]]]:
    """Hairpin braking zone with actuator dynamics.

    Returns the two controllers at a 30 ms caliper, and for each caliper time constant
    the peak rearward balance error of each controller.
    """
    res = simulate_lap(RACE_LAP_CAR)
    window = braking_zone_window(res)
    main = {
        tr.controller: tr
        for tr in (blend_transient(res, window, regen_trims=x) for x in (False, True))
    }
    sweep = [
        (
            tau,
            blend_transient(res, window, caliper_tau=tau, regen_trims=False).peak_rearward,
            blend_transient(res, window, caliper_tau=tau, regen_trims=True).peak_rearward,
        )
        for tau in caliper_taus
    ]
    return main, sweep


def disc_traces(laps: int = 5) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Rear disc temperature over a stint on the generic circuit, BBW, per rule set."""
    res = simulate_lap(RACE_LAP_CAR)
    out = {}
    for rules in ALL_RULES:
        b = blend_lap(res, rules=rules, brake_by_wire=True)
        temps = disc_temperatures(b, CARBON_REAR, laps=laps)
        t = np.concatenate([b.time + k * res.lap_time for k in range(laps)])
        out[rules.name] = (t, temps)
    return out
