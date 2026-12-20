"""Phase 4b: elevation in the lap sim and the Mount Panorama lap."""

import math

import numpy as np
import pytest

from brakelab.laptime import (
    RACE_LAP_CAR,
    arc,
    corner_speed_limit,
    simulate_lap,
    track_from_segments,
)
from brakelab.scenarios_bathurst import ROAD_LAP_CAR, bathurst_study, flat_copy, fmt_lap
from brakelab.tracks import BATHURST, BATHURST_CORNERS

OVAL = [(1000.0, 0.0), arc(180, 80), (1000.0, 0.0), arc(180, 80)]


@pytest.fixture(scope="module")
def laps():
    return bathurst_study()


def test_bathurst_matches_published_facts():
    assert abs(BATHURST.length - 6213) < 30  # 6.213 km
    assert math.hypot(BATHURST.x[-1], BATHURST.y[-1]) < 15  # the loop closes
    rise = BATHURST.elevation.max() - BATHURST.elevation.min()
    assert abs(rise - 174) < 5  # 174 m from Murray's Corner to the top
    assert 0.13 < BATHURST.grade.max() < 0.18  # steepest about 1 in 6
    assert np.argmin(BATHURST.elevation) == pytest.approx(
        BATHURST_CORNERS["Murray's Corner"] / BATHURST.ds, abs=60
    )
    assert math.degrees(BATHURST.curvature.sum() * BATHURST.ds) == pytest.approx(360, abs=1)


def test_flat_tracks_are_unchanged_by_elevation_support():
    flat = track_from_segments("oval", OVAL)
    zero = track_from_segments("oval", OVAL, elevation=[0.0] * len(OVAL))
    assert flat.is_flat and not zero.is_flat
    assert simulate_lap(RACE_LAP_CAR, flat).lap_time == pytest.approx(
        simulate_lap(RACE_LAP_CAR, zero).lap_time, rel=1e-9
    )


def test_elevation_needs_one_height_per_segment():
    with pytest.raises(ValueError):
        track_from_segments("oval", OVAL, elevation=[0.0])


def test_uphill_straight_is_slower_than_downhill():
    # Climb 40 m on the first straight and come back down on the second.
    hilly = track_from_segments("hill oval", OVAL, elevation=[40.0, 40.0, 0.0, 0.0])
    res = simulate_lap(ROAD_LAP_CAR, hilly)
    flat = simulate_lap(ROAD_LAP_CAR, flat_copy(hilly))
    n_straight = int(1000 / hilly.ds)
    top_up = res.v[: n_straight + 20].max()
    half = len(hilly.s) // 2
    top_down = res.v[half : half + n_straight + 20].max()
    assert top_down > top_up
    assert res.lap_time > flat.lap_time


def test_crest_lowers_and_dip_raises_the_corner_limit():
    k = 1 / 100
    flat = corner_speed_limit(ROAD_LAP_CAR, k)
    crest = corner_speed_limit(ROAD_LAP_CAR, k, vert=-1 / 500)
    dip = corner_speed_limit(ROAD_LAP_CAR, k, vert=1 / 500)
    assert crest < flat < dip


def test_lap_times_are_in_the_right_window(laps):
    race, road = laps
    # Faster than Button's 2011 F1 demo lap (1:48.9, not flat out) but in the same class;
    # the road car sits well behind the 2:14 production-car record of a 515 kW GT2 RS.
    assert 95 < race.hilly.lap_time < 115
    assert 150 < road.hilly.lap_time < 190
    assert race.hilly.top_speed_kmh > road.hilly.top_speed_kmh


def test_climb_costs_time_and_descent_gives_some_back(laps):
    for lap in laps:
        assert lap.climb_delta > 0
        assert lap.descent_delta < 0
        assert lap.hilly.lap_time > lap.flat.lap_time  # net loss: you can't get it all back


def test_flat_copy_and_format():
    assert flat_copy(BATHURST).is_flat
    assert fmt_lap(108.88) == "1:48.880"
