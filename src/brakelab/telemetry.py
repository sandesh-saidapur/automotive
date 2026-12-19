"""Correlating the lap simulation against real F1 telemetry.

Phase 4 of BrakeLab. Model correlation (checking a simulation against measured
data) is a core job for vehicle-dynamics and performance engineers. This module:

1. Turns a measured driving line (X, Y positions) into a ``Track`` with curvature.
2. Runs the lap simulation on it.
3. Compares simulated and measured speed against distance.

Real data comes from the open-source FastF1 library (``pip install fastf1``), which
reads the public F1 live-timing feed. It is an optional dependency: everything except
``load_fastf1_lap`` works without it, and the tests use synthetic data.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from brakelab.laptime import LapCar, LapResult, Track, simulate_lap


def _savgol_coeffs(half: int, order: int, deriv: int) -> np.ndarray:
    """Savitzky-Golay filter weights for the ``deriv``-th derivative (unit spacing)."""
    t = np.arange(-half, half + 1, dtype=float)
    vander = np.vander(t, order + 1, increasing=True)
    return np.linalg.pinv(vander)[deriv] * math.factorial(deriv)


def _savgol(a: np.ndarray, half: int, order: int, deriv: int, spacing: float) -> np.ndarray:
    coeffs = _savgol_coeffs(half, order, deriv)[::-1]
    padded = np.pad(a, half, mode="reflect", reflect_type="odd")
    return np.convolve(padded, coeffs, mode="valid") / spacing**deriv


def track_from_xy(
    name: str, x: np.ndarray, y: np.ndarray, ds: float = 2.0, smooth: float = 40.0
) -> Track:
    """Resample a driving line at ``ds`` metres and compute its curvature.

    Curvature needs second derivatives, which amplify position noise badly. A
    Savitzky-Golay filter (a local cubic fitted over ``smooth`` metres) gives smooth
    first and second derivatives while keeping corner shapes much better than a
    plain moving average:

        kappa = (x' y'' - y' x'') / (x'^2 + y'^2)^1.5

    The ends are mirrored rather than wrapped, because a measured lap rarely closes
    exactly.
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    seg = np.hypot(np.diff(x), np.diff(y))
    keep = np.concatenate([[True], seg > 1e-6])
    x, y = x[keep], y[keep]
    s_raw = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    s = np.arange(0.0, s_raw[-1], ds)
    xs = np.interp(s, s_raw, x)
    ys = np.interp(s, s_raw, y)
    half = max(2, round(smooth / ds / 2))
    dx = _savgol(xs, half, 3, 1, ds)
    dy = _savgol(ys, half, 3, 1, ds)
    ddx = _savgol(xs, half, 3, 2, ds)
    ddy = _savgol(ys, half, 3, 2, ds)
    curvature = (dx * ddy - dy * ddx) / np.maximum(dx * dx + dy * dy, 1e-9) ** 1.5
    return Track(name, s, curvature, xs, ys)


@dataclass
class Correlation:
    """Simulated against measured speed on a common distance axis."""

    s: np.ndarray
    v_sim: np.ndarray
    v_meas: np.ndarray
    lap_time_sim: float
    lap_time_meas: float | None

    @property
    def rmse_kmh(self) -> float:
        return float(np.sqrt(np.mean((self.v_sim - self.v_meas) ** 2)) * 3.6)

    @property
    def mean_error_kmh(self) -> float:
        """Positive: the model is faster than reality on average."""
        return float(np.mean(self.v_sim - self.v_meas) * 3.6)

    @property
    def top_speed_error_kmh(self) -> float:
        return float((self.v_sim.max() - self.v_meas.max()) * 3.6)

    @property
    def min_speed_error_kmh(self) -> float:
        return float((self.v_sim.min() - self.v_meas.min()) * 3.6)


def correlate(
    sim: LapResult,
    measured_distance: np.ndarray,
    measured_speed: np.ndarray,
    measured_lap_time: float | None = None,
) -> Correlation:
    """Compare a simulated lap with a measured speed trace (m and m/s)."""
    s = sim.track.s
    v_meas = np.interp(s, measured_distance, measured_speed)
    return Correlation(s, sim.v, v_meas, sim.lap_time, measured_lap_time)


@dataclass
class MeasuredLap:
    """A lap from telemetry: driving line, speed against distance, lap time."""

    label: str
    x: np.ndarray
    y: np.ndarray
    distance: np.ndarray
    speed: np.ndarray  # m/s
    lap_time: float


def load_fastf1_lap(
    year: int,
    event: str,
    session: str = "Q",
    driver: str | None = None,
    cache_dir: str | Path = "~/.cache/brakelab-fastf1",
) -> MeasuredLap:
    """Fetch a lap with FastF1 (fastest lap of ``driver``, or of the session).

    Needs ``pip install fastf1`` and internet access to the F1 live-timing service.
    """
    try:
        import fastf1  # type: ignore[import-not-found]
    except ImportError as exc:  # pragma: no cover - depends on the environment
        raise RuntimeError("Install the optional dependency first: pip install fastf1") from exc

    cache = Path(cache_dir).expanduser()
    cache.mkdir(parents=True, exist_ok=True)
    fastf1.Cache.enable_cache(str(cache))
    ses = fastf1.get_session(year, event, session)
    ses.load(weather=False, messages=False)
    laps = ses.laps.pick_drivers(driver) if driver else ses.laps
    lap = laps.pick_fastest()
    tel = lap.get_telemetry().add_distance()
    # FastF1 positions are in 1/10 m; speed in km/h.
    return MeasuredLap(
        label=f"{year} {event} {session} {lap['Driver']}",
        x=tel["X"].to_numpy() / 10.0,
        y=tel["Y"].to_numpy() / 10.0,
        distance=tel["Distance"].to_numpy(),
        speed=tel["Speed"].to_numpy() / 3.6,
        lap_time=lap["LapTime"].total_seconds(),
    )


def correlate_lap(lc: LapCar, measured: MeasuredLap) -> tuple[LapResult, Correlation]:
    """Build the track from the measured line, simulate it, and compare."""
    track = track_from_xy(measured.label, measured.x, measured.y)
    sim = simulate_lap(lc, track)
    # Distances can differ slightly; scale measured distance onto the track length.
    scale = track.length / measured.distance[-1]
    return sim, correlate(sim, measured.distance * scale, measured.speed, measured.lap_time)
