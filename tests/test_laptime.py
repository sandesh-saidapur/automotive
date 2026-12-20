import math
from dataclasses import replace

import numpy as np
import pytest

from brakelab.laptime import (
    GENERIC_CIRCUIT,
    RACE_LAP_CAR,
    arc,
    close_segments,
    corner_speed_limit,
    design_gearbox,
    simulate_lap,
    track_from_segments,
)
from brakelab.scenarios_lap import downshift_sweep, rear_braking_split, shift_time_lap_cost
from brakelab.telemetry import MeasuredLap, correlate, correlate_lap, track_from_xy

LC = RACE_LAP_CAR


@pytest.fixture(scope="module")
def lap():
    return simulate_lap(LC)


def test_generic_circuit_closes_and_turns_once():
    t = GENERIC_CIRCUIT
    assert math.hypot(t.x[-1], t.y[-1]) < 30
    assert np.degrees(np.sum(t.curvature) * t.ds) == pytest.approx(360, abs=5)


def test_close_segments_fixes_an_open_layout():
    segs = [
        (500, 0),
        arc(90, 50),
        (300, 0),
        arc(90, 50),
        (400, 0),
        arc(90, 50),
        (300, 0),
        arc(90, 50),
    ]
    closed = track_from_segments("box", segs, smooth=0)
    assert math.hypot(closed.x[-1], closed.y[-1]) < 15  # step discretisation only
    assert all(length > 0 for length, _ in close_segments(segs))


def test_corner_limit_matches_grip_with_downforce():
    v = corner_speed_limit(LC, 1 / 100)
    body = LC.car.body
    load = body.mass * 9.81 + body.downforce(v)
    grip = LC.mu_at(load) * load / body.mass
    # Slightly below pure grip: some rear grip is spent driving against drag.
    assert 0.9 * grip < v * v / 100 < grip
    assert corner_speed_limit(LC, 0.0) >= 100  # straights are not grip limited


def test_circle_track_runs_at_the_corner_limit():
    ring = track_from_segments("ring", [arc(360, 150)], smooth=0, close=False)
    res = simulate_lap(LC, ring)
    # The arc is rounded to whole steps with its angle kept, so use its own curvature.
    assert abs(ring.curvature[0] - 1 / 150) < 1e-5
    assert np.allclose(res.v, corner_speed_limit(LC, ring.curvature[0]), rtol=1e-6)


def test_lap_is_plausible(lap):
    assert 55 < lap.lap_time < 70
    assert 330 < lap.top_speed_kmh < 360
    assert 4.5 < -lap.ax.min() / 9.81 < 6.5  # F1-like peak braking
    assert lap.upshifts > 0 and lap.downshifts > 0
    assert lap.rpm.max() <= 15_050


def test_downshifts_never_over_rev(lap):
    braking = lap.ax < -0.5
    assert lap.rpm[braking].max() < 15_050


def test_shift_time_costs_lap_time_linearly():
    costs = dict(shift_time_lap_cost(times=(0.0, 0.05, 0.1)))
    assert costs[0.05] > 0.05
    assert costs[0.1] == pytest.approx(2 * costs[0.05], rel=0.15)


def test_engine_braking_split(lap):
    split = rear_braking_split(lap)
    assert 0.05 < split.mean_engine_share < 0.3
    assert np.all(split.engine <= split.rear_force + 1e-9)
    sweep = downshift_sweep(rpms=(11_000, 14_000))
    assert sweep[1][1] > sweep[0][1]  # later downshifts, more engine braking


def test_design_gearbox_hits_target_speeds():
    eng, r = LC.car.engine, LC.car.body.wheel_radius
    gb = design_gearbox(LC.car.gearbox, 100, 340, eng.rev_limit, r)
    omega = eng.rev_limit * 2 * math.pi / 60
    assert omega / gb.total_ratio(1) * r * 3.6 == pytest.approx(100)
    assert omega / gb.total_ratio(8) * r * 3.6 == pytest.approx(340)
    assert list(gb.ratios) == sorted(gb.ratios, reverse=True)


def test_short_top_gear_is_slower():
    eng, r = LC.car.engine, LC.car.body.wheel_radius
    short = design_gearbox(LC.car.gearbox, 110, 300, eng.rev_limit, r)
    assert simulate_lap(LC.with_gearbox(short)).lap_time > simulate_lap(LC).lap_time + 0.3


def test_track_from_xy_recovers_a_circle():
    th = np.linspace(0, 2 * np.pi, 3000, endpoint=False)
    t = track_from_xy("c", 120 * np.cos(th), 120 * np.sin(th))
    assert np.median(t.curvature) == pytest.approx(1 / 120, rel=0.01)
    interior = t.curvature[50:-50]
    assert interior.std() < 1e-4


def test_round_trip_correlation_with_noise(lap):
    """Simulate, pretend the result is telemetry (with position noise), correlate."""
    rng = np.random.default_rng(0)
    g = GENERIC_CIRCUIT
    measured = MeasuredLap(
        "synthetic",
        g.x + rng.normal(0, 0.3, g.x.size),
        g.y + rng.normal(0, 0.3, g.y.size),
        g.s,
        lap.v,
        lap.lap_time,
    )
    sim, corr = correlate_lap(LC, measured)
    # Curvature from noisy positions is the main uncertainty in correlation work:
    # smoothing removes noise but also opens up tight corners a little.
    assert abs(sim.lap_time - lap.lap_time) < 3.0
    assert corr.rmse_kmh < 25


def test_correlate_identical_is_zero(lap):
    c = correlate(lap, lap.track.s, lap.v, lap.lap_time)
    assert c.rmse_kmh == pytest.approx(0, abs=1e-9)
    assert c.mean_error_kmh == pytest.approx(0, abs=1e-9)


def test_seamless_preset_has_no_gap():
    assert replace(LC.car.gearbox).shift_time == 0.0
