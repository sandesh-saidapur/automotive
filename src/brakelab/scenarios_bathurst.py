"""Phase 4b: a lap of Mount Panorama, Bathurst, with its 174 m of elevation."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from brakelab.drivetrain import ROAD_CAR_RWD
from brakelab.laptime import RACE_LAP_CAR, LapCar, LapResult, Track, simulate_lap
from brakelab.tracks import BATHURST
from brakelab.tyre import ROAD_DRY_COMBINED

ROAD_LAP_CAR = LapCar(ROAD_CAR_RWD, ROAD_DRY_COMBINED, upshift_rpm=6600.0, downshift_rpm=5500.0)

# Reference laps (Wikipedia "Mount Panorama Circuit"; Drive.com.au, 2019).
REFERENCE_LAPS = {
    "Jenson Button, McLaren MP4-23 F1 demo (2011, unofficial)": 108.88,
    "Christopher Mies, Audi R8 LMS GT3 (2018, official record)": 119.291,
    "Chaz Mostert, Ford Mustang Supercar (2019, Supercars record)": 124.7602,
    "Porsche 911 GT2 RS (2019, production car record)": 134.24,
}

# Where the climb ends: the top of the mountain, just before McPhillamy Park.
SUMMIT_INDEX = int(np.argmax(BATHURST.elevation))


def flat_copy(track: Track) -> Track:
    """The same layout with the elevation removed."""
    return replace(track, z=None, name=f"{track.name} (flattened)")


@dataclass
class BathurstLap:
    label: str
    hilly: LapResult
    flat: LapResult

    @property
    def climb_time(self) -> float:
        """Start line to the summit, s."""
        return float(self.hilly.time[SUMMIT_INDEX])

    @property
    def descent_time(self) -> float:
        return self.hilly.lap_time - self.climb_time

    @property
    def climb_delta(self) -> float:
        """Time the hills cost on the way up compared with a flat track, s."""
        return self.climb_time - float(self.flat.time[SUMMIT_INDEX])

    @property
    def descent_delta(self) -> float:
        return self.descent_time - (self.flat.lap_time - float(self.flat.time[SUMMIT_INDEX]))

    def speed_at(self, s: float) -> float:
        """Speed in km/h at distance ``s`` from the start line."""
        return float(np.interp(s, self.hilly.track.s, self.hilly.v) * 3.6)


def bathurst_lap(lc: LapCar, label: str, track: Track = BATHURST) -> BathurstLap:
    return BathurstLap(label, simulate_lap(lc, track), simulate_lap(lc, flat_copy(track)))


def bathurst_study() -> list[BathurstLap]:
    return [
        bathurst_lap(RACE_LAP_CAR, "race car (F1-style, 800 kg, downforce)"),
        bathurst_lap(ROAD_LAP_CAR, "road car (1600 kg, 190 kW, road tyres)"),
    ]


def fmt_lap(t: float) -> str:
    m, s = divmod(t, 60)
    return f"{int(m)}:{s:06.3f}"
