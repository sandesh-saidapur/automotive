import pytest

from brakelab.drivetrain import (
    RACE_CAR_RWD,
    ROAD_CAR_RWD,
    drive_slip,
    simulate_acceleration,
)
from brakelab.powertrain import (
    LOCKED_DIFF,
    LSD,
    OPEN_DIFF,
    RACE_ENGINE,
    RACE_GEARBOX,
    RACE_MGUK,
    ROAD_ENGINE,
    RPM,
)
from brakelab.scenarios_drivetrain import (
    shift_time_sweep,
    split_grip_launch,
    upshift_rpm_sweep,
    with_shift_time,
)
from brakelab.simulation import kmh
from brakelab.tyre import DRY_ASPHALT, RACE_SLICK


def test_engine_curves_and_power():
    assert ROAD_ENGINE.torque(3000 * RPM) == pytest.approx(350)
    assert ROAD_ENGINE.torque(7000 * RPM) < 0  # above the limiter: no drive
    peak_kw = RACE_ENGINE.power(RACE_ENGINE.peak_power_rpm() * RPM) / 1000
    assert 380 < peak_kw < 450  # about 400 kW from the combustion engine


def test_mguk_is_power_limited():
    assert RACE_MGUK.torque(100.0) == pytest.approx(500.0)
    omega = 12_000 * RPM
    assert RACE_MGUK.torque(omega) * omega == pytest.approx(350_000.0)


def test_race_gearing_reaches_about_350_kmh_on_the_limiter():
    wheel = RACE_ENGINE.rev_limit * RPM / RACE_GEARBOX.total_ratio(8)
    assert 330 < wheel * RACE_CAR_RWD.body.wheel_radius * 3.6 < 370


def test_drive_slip_sign():
    assert drive_slip(11.0, 1.0, 10.0) > 0
    assert drive_slip(9.0, 1.0, 10.0) < 0
    assert drive_slip(10.0, 1.0, 10.0) == 0


def test_diff_locking_torque():
    assert OPEN_DIFF.locking_torque(2000, 10.0) == 0.0
    assert LSD.locking_torque(2000, 10.0) == pytest.approx(50 + 0.25 * 2000)
    assert LOCKED_DIFF.locking_torque(2000, 0.01) == pytest.approx(30.0)


def test_road_car_performance_is_plausible():
    r = simulate_acceleration(ROAD_CAR_RWD, DRY_ASPHALT, target_speed=kmh(105))
    assert 5.0 < r.time_between(3.0, kmh(100)) < 7.5
    assert r.shift_times  # it changed gear
    assert r.gear.max() >= 3


def test_race_car_performance_is_f1_like():
    r = simulate_acceleration(RACE_CAR_RWD, RACE_SLICK, target_speed=kmh(205))
    assert 1.6 < r.time_between(3.0, kmh(100)) < 2.8
    assert 1.5 < r.time_between(kmh(100), kmh(200)) < 2.6


def test_never_exceeds_tyre_limit():
    r = simulate_acceleration(RACE_CAR_RWD, RACE_SLICK, target_speed=kmh(200))
    assert r.accel.max() < 1.7 * 9.81 * 1.6  # slick peak friction with rear load share


def test_torque_gap_during_conventional_shift():
    r = simulate_acceleration(
        with_shift_time(ROAD_CAR_RWD, 0.25), DRY_ASPHALT, target_speed=kmh(80)
    )
    t0 = r.shift_times[1]
    gap = (r.t > t0 + 0.05) & (r.t < t0 + 0.2)
    assert abs(r.shaft_torque[gap]).max() < 100  # clutch open: almost no torque


def test_seamless_beats_slow_shifts():
    sweeps = shift_time_sweep(times=(0.0, 0.1))
    for pts in sweeps.values():
        assert pts[1].time > 0.3  # 100 ms per shift costs real time


def test_best_upshift_is_below_the_limiter():
    pts = upshift_rpm_sweep(rpms=[11_000, 13_500, 14_700])
    best = min(pts, key=lambda p: p.time)
    assert best.value == 13_500


def test_split_grip_differentials():
    res = split_grip_launch()
    open_, lsd, locked = (res[k] for k in ("open", "limited-slip", "locked"))
    assert open_.t[-1] > 2 * lsd.t[-1] > 2 * locked.t[-1]
    assert abs(open_.mean_yaw_moment()) < 50
    assert locked.mean_yaw_moment() > lsd.mean_yaw_moment() > 0
