import pytest

from brakelab.controllers import NoABS, PISlipController, RuleBasedABS
from brakelab.simulation import SimConfig, ideal_stopping_distance, kmh, simulate
from brakelab.tyre import DRY_ASPHALT, WET_ASPHALT
from brakelab.vehicle import RACE_CAR, ROAD_CAR, QuarterCar

V0 = kmh(100)


def _pi(car=ROAD_CAR):
    return PISlipController(feedforward_torque=0.3 * car.normal_load * car.wheel_radius)


def test_locked_wheel_matches_sliding_physics():
    """Without drag, a locked wheel stops in v^2 / (2 mu_locked g) plus lock-up time."""
    car = QuarterCar(drag_area=0.0)
    result = simulate(car, DRY_ASPHALT, NoABS(), V0)
    expected = ideal_stopping_distance(V0, DRY_ASPHALT.locked_mu)
    assert result.locked_fraction > 0.9
    assert result.stopping_distance == pytest.approx(expected, rel=0.03)


def test_nothing_beats_physics():
    for ctrl in (NoABS(), RuleBasedABS(), _pi()):
        r = simulate(ROAD_CAR, DRY_ASPHALT, ctrl, V0)
        assert r.stopping_distance >= ideal_stopping_distance(V0, 1.0, ROAD_CAR) * 0.999


@pytest.mark.parametrize("tyre", [DRY_ASPHALT, WET_ASPHALT], ids=["dry", "wet"])
def test_abs_prevents_lockup_and_shortens_stop(tyre):
    locked = simulate(ROAD_CAR, tyre, NoABS(), V0)
    for ctrl in (RuleBasedABS(), _pi()):
        r = simulate(ROAD_CAR, tyre, ctrl, V0)
        assert r.locked_fraction < 0.02
        assert r.stopping_distance < locked.stopping_distance


def test_pi_holds_target_slip():
    r = simulate(ROAD_CAR, DRY_ASPHALT, _pi(), V0)
    steady = r.slip[(r.t > 0.5) & (r.v > 5)]
    assert abs(steady.mean() - 0.12) < 0.01
    assert steady.std() < 0.01


def test_step_size_convergence():
    coarse = simulate(ROAD_CAR, DRY_ASPHALT, RuleBasedABS(), V0, config=SimConfig(plant_dt=1e-4))
    fine = simulate(ROAD_CAR, DRY_ASPHALT, RuleBasedABS(), V0, config=SimConfig(plant_dt=2.5e-5))
    assert coarse.stopping_distance == pytest.approx(fine.stopping_distance, rel=0.01)


def test_robust_to_speed_noise():
    noisy = simulate(ROAD_CAR, DRY_ASPHALT, _pi(), V0, config=SimConfig(speed_noise_std=0.1))
    assert noisy.locked_fraction < 0.02


def test_race_car_runs():
    r = simulate(RACE_CAR, DRY_ASPHALT, _pi(RACE_CAR), kmh(300))
    assert r.stopping_distance > 0
    assert r.locked_fraction < 0.02
