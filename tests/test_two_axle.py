import pytest

from brakelab.controllers import NoABS, PISlipController
from brakelab.scenarios2 import balance_sweep, race_driver, repeated_road_stops
from brakelab.simulation import ideal_stopping_distance, kmh
from brakelab.thermal import CARBON_FRONT, ROAD_IRON_FRONT
from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ROAD_CAR_2AXLE,
    PerAxleABS,
    ideal_brake_balance,
    simulate_two_axle,
)
from brakelab.tyre import DRY_ASPHALT, RACE_SLICK
from brakelab.vehicle import GRAVITY


def test_static_loads_sum_to_weight():
    for car in (ROAD_CAR_2AXLE, RACE_CAR_2AXLE):
        f, r = car.axle_loads(0.0, 0.0)
        assert f + r == pytest.approx(car.mass * GRAVITY)


def test_braking_moves_load_forward_and_keeps_total():
    car = ROAD_CAR_2AXLE
    f0, r0 = car.axle_loads(20.0, 0.0)
    f1, r1 = car.axle_loads(20.0, 8.0)
    assert f1 > f0 and r1 < r0
    assert f1 + r1 == pytest.approx(f0 + r0)


def test_downforce_adds_load_with_speed_squared():
    car = RACE_CAR_2AXLE
    w = car.mass * GRAVITY
    extra_100 = sum(car.axle_loads(kmh(100), 0)) - w
    extra_200 = sum(car.axle_loads(kmh(200), 0)) - w
    assert extra_200 == pytest.approx(4 * extra_100)
    assert sum(car.axle_loads(kmh(300), 0)) > 2.5 * w  # F1-like downforce


def test_ideal_balance_is_front_biased_and_sensible():
    assert 0.7 < ideal_brake_balance(ROAD_CAR_2AXLE, DRY_ASPHALT, kmh(100)) < 0.85
    assert 0.5 < ideal_brake_balance(RACE_CAR_2AXLE, RACE_SLICK, kmh(300)) < 0.65


def _abs():
    return PerAxleABS(
        PISlipController(feedforward_torque=1000.0),
        PISlipController(feedforward_torque=1000.0),
        driver_demand=6700.0,
    )


def test_road_car_abs_beats_locking_and_respects_physics():
    v0 = kmh(100)
    locked = simulate_two_axle(ROAD_CAR_2AXLE, DRY_ASPHALT, PerAxleABS(NoABS(), NoABS(), 6700), v0)
    abs_run = simulate_two_axle(ROAD_CAR_2AXLE, DRY_ASPHALT, _abs(), v0)
    assert locked.locked_fraction > 0.8
    assert abs_run.locked_fraction == 0.0
    assert abs_run.distance < locked.distance
    assert abs_run.distance > ideal_stopping_distance(v0, 1.0) * 0.95  # drag helps a little


def test_brake_energy_matches_kinetic_energy():
    car = ROAD_CAR_2AXLE
    v0 = kmh(100)
    r = simulate_two_axle(car, DRY_ASPHALT, _abs(), v0)
    kinetic = 0.5 * car.mass * (v0**2 - r.v[-1] ** 2)
    brakes = r.energy_front + r.energy_rear
    # The rest goes to drag and tyre slip, so brakes take most but not all of it.
    assert 0.8 * kinetic < brakes < kinetic


def test_race_car_reaches_f1_like_deceleration():
    r = simulate_two_axle(
        RACE_CAR_2AXLE,
        RACE_SLICK,
        race_driver(RACE_CAR_2AXLE, RACE_SLICK, 0.59),
        kmh(300),
        kmh(80),
        initial_temps=(650, 650),
    )
    assert 4.5 < r.peak_decel_g < 6.5


def test_balance_sweep_finds_ideal_and_flags_rear_locking():
    points, migration = balance_sweep(balances=[0.50, 0.55, 0.59, 0.63, 0.68])
    best = min(points, key=lambda p: p.distance)
    assert best.balance == pytest.approx(0.59, abs=0.011)
    assert points[0].rear_limited > 0.5  # 50% front: rear locks first
    assert points[-1].rear_limited == 0.0
    assert migration.distance <= best.distance + 0.5


def test_friction_tables():
    assert CARBON_FRONT.relative_friction(50) < 0.6  # cold carbon is weak
    assert CARBON_FRONT.relative_friction(600) == 1.0
    assert ROAD_IRON_FRONT.relative_friction(300) == 1.0
    assert ROAD_IRON_FRONT.relative_friction(700) < 0.6  # fade


def test_cooling_approaches_ambient():
    t = ROAD_IRON_FRONT.cool(500.0, kmh(100), 600.0)
    assert ROAD_IRON_FRONT.ambient < t < 100.0


def test_repeated_stops_heat_up_and_fade():
    stops = repeated_road_stops(stops=10)
    temps = [z.peak_temp_front for z in stops]
    assert all(b > a for a, b in zip(temps, temps[1:], strict=False))
    assert stops[-1].distance > 1.1 * stops[0].distance
