"""Real circuits for the lap simulator, built from public track facts.

These layouts are hand-built from corner lists, straight lengths and heights that are
published for each circuit. They are good enough for lap-time and braking studies but
are not surveyed centrelines: corner radii in particular are estimates.
"""

from __future__ import annotations

import numpy as np

from brakelab.laptime import arc, close_segments, track_from_segments

# ---------------------------------------------------------------------------
# Mount Panorama, Bathurst (New South Wales, Australia)
# ---------------------------------------------------------------------------
# Public facts used (Wikipedia "Mount Panorama Circuit", Bathurst Regional Council):
#   * 6.213 km lap, run anticlockwise.
#   * 174 m between the lowest point (Murray's Corner) and the highest (near Sulman Park).
#   * Mountain Straight about 1.1 km uphill; Conrod Straight 1.916 km downhill with two
#     crests and The Chase chicane; steepest grade about 1 in 6 out of The Cutting.
# Each entry is (segment, height in m above Murray's Corner at the end of that segment).
_BATHURST: list[tuple[tuple[float, float], float]] = [
    ((480.0, 0.0), 6.0),  # start line to Hell Corner, rising gently
    (arc(90, 40), 8.0),  # Hell Corner, 90 degree left
    ((540.0, 0.0), 30.0),  # Mountain Straight, first half
    (arc(-5, 600), 33.0),  # gentle kink
    ((540.0, 0.0), 62.0),  # Mountain Straight, second half, steeper
    (arc(-90, 55), 68.0),  # Griffins Bend, right
    ((220.0, 0.0), 82.0),
    (arc(60, 32), 86.0),  # The Cutting, first left
    ((60.0, 0.0), 90.0),
    (arc(60, 34), 95.0),  # The Cutting, second left
    ((170.0, 0.0), 122.0),  # steep 1-in-6 exit
    (arc(-60, 65), 132.0),  # Quarry / Reid Park, right
    ((120.0, 0.0), 138.0),
    (arc(50, 85), 144.0),  # Reid Park, left
    ((230.0, 0.0), 140.0),  # short drop before Sulman Park
    (arc(60, 90), 154.0),  # Sulman Park, climbing left
    ((300.0, 0.0), 174.0),  # top of the mountain
    (arc(45, 220), 170.0),  # McPhillamy Park, fast blind left
    ((250.0, 0.0), 164.0),
    (arc(-100, 30), 166.0),  # Skyline, sharp descending right
    (arc(40, 36), 161.0),  # The Esses
    (arc(-50, 36), 156.0),
    (arc(70, 30), 150.0),  # The Dipper, left
    ((180.0, 0.0), 126.0),
    (arc(100, 24), 120.0),  # Forrest's Elbow, slow left onto Conrod
    ((600.0, 0.0), 86.0),  # Conrod Straight, first crest ahead
    ((600.0, 0.0), 50.0),  # second crest
    (arc(-20, 160), 44.0),  # The Chase, right kink
    (arc(50, 65), 40.0),  # The Chase, left
    (arc(-30, 100), 36.0),  # The Chase, right
    ((500.0, 0.0), 2.0),  # run down to Murray's
    (arc(90, 30), 0.0),  # Murray's Corner, lowest point
    ((390.0, 0.0), 2.0),  # pit straight to the line
]

BATHURST = track_from_segments(
    "Mount Panorama, Bathurst",
    [seg for seg, _ in _BATHURST],
    elevation=[z for _, z in _BATHURST],
    elevation_smooth=60.0,
    min_straight=30.0,
)

# Named corners: index into ``_BATHURST`` -> label, for plots.
_BATHURST_NAMES = {
    1: "Hell Corner",
    5: "Griffins Bend",
    9: "The Cutting",
    13: "Reid Park",
    15: "Sulman Park",
    17: "McPhillamy Park",
    19: "Skyline",
    22: "The Dipper",
    24: "Forrest's Elbow",
    28: "The Chase",
    31: "Murray's Corner",
}


def _corner_positions() -> dict[str, float]:
    segs = close_segments([seg for seg, _ in _BATHURST], min_straight=30.0)
    ends = np.cumsum([length for length, _ in segs])
    starts = ends - np.array([length for length, _ in segs])
    return {name: float(0.5 * (starts[i] + ends[i])) for i, name in _BATHURST_NAMES.items()}


BATHURST_CORNERS = _corner_positions()
