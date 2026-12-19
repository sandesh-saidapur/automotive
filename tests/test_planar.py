import math

import pytest

from brakelab.planar import ROAD_CAR_PLANAR, ConstantPedal, simulate_planar
from brakelab.scenarios3 import brake_and_swerve, trail_braking_map
from brakelab.simulation import kmh
from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ideal_brake_balance,
    ideal_brake_balance_load_sensitive,
)
from brakelab.tyre import RACE_SLICK_COMBINED, ROAD_DRY_COMBINED

T = ROAD_DRY_COMBINED
KP = T.slip_peak


def test_pure_slip_matches_longitudinal_tyre():
    fz = 4000.0
    fb, fy = T.forces(0.1, 0.0, fz, fz, KP)
    assert fy == pytest.approx(0.0)
    assert fb == pytest.approx(T.longitudinal.friction(0.1) * fz)


def test_lateral_force_peaks_at_alpha_peak():
    fz = 4000.0
    peak = math.radians(T.alpha_peak_deg)
    _, f_peak = T.forces(0.0, peak, fz, fz, KP)
    _, f_less = T.forces(0.0, 0.5 * peak, fz, fz, KP)
    _, f_more = T.forces(0.0, 2 * peak, fz, fz, KP)
    assert f_peak == pytest.approx(T.longitudinal.d * fz, rel=1e-3)
    assert f_less < f_peak and f_more < f_peak


def test_friction_circle_and_locked_wheel():
    fz = 4000.0
    alpha = math.radians(3.0)
    _, fy_free = T.forces(0.0, alpha, fz, fz, KP)
    fb, fy_locked = T.forces(1.0, alpha, fz, fz, KP)
    assert fy_locked < 0.2 * fy_free  # a locked wheel barely steers
    assert math.hypot(fb, fy_locked) <= T.longitudinal.d * fz * 1.001


def test_load_sensitivity_reduces_friction_coefficient():
    assert T.load_scale(8000, 4000) < 1.0 < T.load_scale(2000, 4000)


def test_straight_line_stays_straight():
    r = simulate_planar(ROAD_CAR_PLANAR, T, ConstantPedal(3000, 0.78), kmh(100), lambda t: 0.0)
    assert abs(r.y[-1]) < 1e-6
    assert r.max_sideslip_deg < 1e-6


def test_steady_cornering_matches_kinematics():
    """At steady state lateral acceleration equals u * r, and the car understeers."""
    delta = math.radians(1.0)
    r = simulate_planar(
        ROAD_CAR_PLANAR,
        T,
        ConstantPedal(0, 0.78),
        kmh(80),
        lambda t: delta,
        hold_speed_until=4.0,
        duration=4.0,
    )
    u, yaw = r.u[-1], r.r[-1]
    assert r.lat_accel[-1] == pytest.approx(u * yaw, rel=0.02)
    kinematic_yaw = u * delta / ROAD_CAR_PLANAR.body.wheelbase
    assert 0 < yaw < kinematic_yaw  # understeer: turns less than geometry alone


def test_brake_and_swerve_story():
    res = brake_and_swerve()
    locked, good, bad = res.values()
    assert abs(locked.y[-1]) < 1.0  # locked wheels go straight on
    assert good.y[-1] > 3.0 and good.max_sideslip_deg < 5.0  # ABS steers and stays stable
    assert bad.spun()  # same rear slip: brake oversteer


def test_trail_braking_rear_bias_spins_front_bias_holds():
    smap = trail_braking_map(balances=[0.52, 0.68], pedal_fractions=[0.2, 0.5])
    light, medium = smap.max_sideslip
    assert light.max() < 5  # light braking is fine at any balance
    assert medium[0] > 15  # rear-biased: spins
    assert medium[1] < 5  # front-biased: stable


def test_load_sensitive_balance_moves_with_speed():
    lo = ideal_brake_balance_load_sensitive(RACE_CAR_2AXLE, RACE_SLICK_COMBINED, kmh(80))
    hi = ideal_brake_balance_load_sensitive(RACE_CAR_2AXLE, RACE_SLICK_COMBINED, kmh(300))
    plain = ideal_brake_balance(RACE_CAR_2AXLE, RACE_SLICK_COMBINED.longitudinal, kmh(300))
    assert lo - hi > 0.03
    assert hi < plain
