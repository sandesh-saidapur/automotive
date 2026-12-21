"""Phase 5: brake-by-wire blending, recovery limits, transients and disc temperature."""

import numpy as np
import pytest

from brakelab.bbw import (
    NO_RECOVERY,
    RULES_2014,
    RULES_2026,
    blend_lap,
    blend_transient,
    disc_temperatures,
    regen_force_limit,
)
from brakelab.laptime import RACE_LAP_CAR, simulate_lap
from brakelab.scenarios_lap import braking_zone_window
from brakelab.thermal import CARBON_REAR
from brakelab.tracks import BATHURST


@pytest.fixture(scope="module")
def lap():
    return simulate_lap(RACE_LAP_CAR)


@pytest.fixture(scope="module")
def blends(lap):
    return {
        (rules.name, bbw): blend_lap(lap, rules=rules, brake_by_wire=bbw)
        for rules in (NO_RECOVERY, RULES_2014, RULES_2026)
        for bbw in (False, True)
    }


def test_regen_respects_torque_and_power_limits():
    r = RACE_LAP_CAR.car.body.wheel_radius
    for v in (20.0, 50.0, 90.0):
        for gear in (1, 4, 8):
            f = regen_force_limit(RACE_LAP_CAR, RULES_2026, v, gear)
            assert f * v <= 350_000 * 1.0001  # power at the wheel
            i = RACE_LAP_CAR.car.gearbox.total_ratio(gear)
            assert f <= 500 * i / r + 1e-6  # crank torque through the gears
    assert regen_force_limit(RACE_LAP_CAR, NO_RECOVERY, 50.0, 4) == 0.0
    assert regen_force_limit(RACE_LAP_CAR, RULES_2026, 0.5, 1) == 0.0


def test_every_sample_adds_up(blends):
    for b in blends.values():
        delivered = b.friction_front + b.friction_rear + b.engine + b.regen
        assert np.allclose(delivered[b.braking], b.total[b.braking], rtol=1e-9, atol=1e-6)
        assert np.all(b.friction_rear >= -1e-9) and np.all(b.regen >= 0)


def test_brake_by_wire_holds_the_balance(blends):
    for rules in (NO_RECOVERY, RULES_2014, RULES_2026):
        bbw = blends[(rules.name, True)]
        conv = blends[(rules.name, False)]
        assert bbw.max_balance_shift == pytest.approx(0.0, abs=1e-6)
        assert bbw.rear_overload < 0.02  # rears stay within grip
        assert conv.max_balance_shift > 10  # engine braking alone moves it
    # More regen makes a conventional system worse.
    shifts = [
        blends[(r.name, False)].max_balance_shift for r in (NO_RECOVERY, RULES_2014, RULES_2026)
    ]
    assert shifts == sorted(shifts)
    assert blends[(RULES_2026.name, False)].rear_overload > 0.5  # rears would lock


def test_harvest_limit_is_enforced():
    res = simulate_lap(RACE_LAP_CAR, BATHURST)
    capped = blend_lap(res, rules=RULES_2014, brake_by_wire=False)
    assert capped.harvested == pytest.approx(RULES_2014.harvest_limit, rel=1e-3)
    free = blend_lap(res, rules=RULES_2026)
    assert free.harvested < RULES_2026.harvest_limit  # rear regen alone can't reach 8.5 MJ


def test_more_regen_means_colder_rear_discs(blends):
    temps = [
        disc_temperatures(blends[(r.name, True)], CARBON_REAR, laps=3).mean()
        for r in (NO_RECOVERY, RULES_2014, RULES_2026)
    ]
    assert temps[0] > temps[1] > temps[2]
    assert temps[2] < 400  # below the carbon working window


def test_regen_trim_cancels_caliper_lag(lap):
    window = braking_zone_window(lap)
    slow = [
        blend_transient(lap, window, caliper_tau=tau, regen_trims=False) for tau in (0.01, 0.06)
    ]
    trim = [blend_transient(lap, window, caliper_tau=tau, regen_trims=True) for tau in (0.01, 0.06)]
    assert slow[1].peak_rearward > slow[0].peak_rearward  # slower caliper, bigger error
    assert trim[1].peak_rearward < 0.5 * slow[1].peak_rearward
    assert trim[1].peak_rearward == pytest.approx(trim[0].peak_rearward, abs=0.05)
    assert trim[1].rms_error < slow[1].rms_error
