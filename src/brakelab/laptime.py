"""Quasi-steady-state lap simulation with gears, shifts and engine braking.

Phase 4 of BrakeLab. This is the classic lap-time tool used across motorsport:

1. Split the track into short steps with a known curvature.
2. **Cornering limit.** At every step find the fastest speed the tyres can hold around
   that curvature, with downforce: ``v^2 |kappa| = mu(Fz) (m g + DF(v)) / m``, where
   ``mu(Fz)`` includes tyre load sensitivity from phase 2b.
3. **Forward pass.** Accelerate as hard as the engine, gearbox and rear tyres allow,
   using whatever grip is left after cornering (friction ellipse).
4. **Backward pass.** Brake as late and hard as the tyres allow.
5. The speed trace is the lower of the two passes. Lap time is ``sum(ds / v)``.

Tracks can also carry an elevation profile (phase 4b). Gradient then adds
``-g sin(theta)`` to the longitudinal acceleration, and vertical curvature changes the
tyre load: a dip (compression) presses the car down with ``v^2 kappa_v``, a crest
unloads it and takes grip away exactly where drivers often have to brake or turn.

On top of that it tracks the gear: upshifts at a set engine speed (and a torque gap
for each upshift if the gearbox is not seamless), and downshifts in braking zones as
soon as the lower gear would not over-rev the engine. Each downshift adds engine
braking at the rear axle, which the rear brakes must then give back.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from functools import cached_property

import numpy as np

from brakelab.drivetrain import RACE_CAR_RWD, DrivetrainCar
from brakelab.powertrain import RPM, Gearbox
from brakelab.tyre import RACE_SLICK_COMBINED, CombinedSlipTyre
from brakelab.vehicle import GRAVITY

# ---------------------------------------------------------------------------
# Track
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Track:
    """A closed track sampled every ``ds`` metres.

    Attributes:
        name: Label.
        s: Distance from the start line, m.
        curvature: Signed curvature 1/R, 1/m (positive = left turn).
        x, y: Ground coordinates for plotting, m.
        z: Optional elevation, m. ``None`` means a flat track.
    """

    name: str
    s: np.ndarray
    curvature: np.ndarray
    x: np.ndarray
    y: np.ndarray
    z: np.ndarray | None = None

    @property
    def is_flat(self) -> bool:
        return self.z is None

    @property
    def elevation(self) -> np.ndarray:
        return np.zeros_like(self.s) if self.z is None else self.z

    @property
    def grade(self) -> np.ndarray:
        """Slope dz/ds (positive = uphill), from a periodic central difference."""
        z = self.elevation
        return (np.roll(z, -1) - np.roll(z, 1)) / (2 * self.ds)

    @property
    def vertical_curvature(self) -> np.ndarray:
        """d^2z/ds^2, 1/m. Positive in a dip (compression), negative over a crest."""
        z = self.elevation
        return (np.roll(z, -1) - 2 * z + np.roll(z, 1)) / self.ds**2

    @property
    def length(self) -> float:
        return float(self.s[-1] + (self.s[1] - self.s[0]))

    @property
    def ds(self) -> float:
        return float(self.s[1] - self.s[0])


def close_segments(segments: list[tuple[float, float]], min_straight: float = 100.0):
    """Adjust straight lengths (least change) so the layout ends where it started.

    With all corner angles fixed, every straight's displacement is linear in its
    length, so closing the loop is a small constrained least-squares problem.
    """
    heading = 0.0
    corner_dx = np.zeros(2)
    dirs = []
    idx = []
    for k, (length, radius) in enumerate(segments):
        if radius == 0:
            dirs.append((math.cos(heading), math.sin(heading)))
            idx.append(k)
        else:
            phi = length / radius
            corner_dx += radius * np.array(
                [
                    math.sin(heading + phi) - math.sin(heading),
                    -math.cos(heading + phi) + math.cos(heading),
                ]
            )
            heading += phi
    a = np.array(dirs).T  # 2 x n_straights
    l0 = np.array([segments[k][0] for k in idx])
    # pinv, not solve: when all straights are parallel (an oval) a @ a.T is singular.
    correction = a.T @ np.linalg.pinv(a @ a.T) @ (a @ l0 + corner_dx)
    lengths = np.maximum(l0 - correction, min_straight)
    out = list(segments)
    for k, length in zip(idx, lengths, strict=True):
        out[k] = (float(length), 0.0)
    return out


def track_from_segments(
    name: str,
    segments: list[tuple[float, float]],
    ds: float = 2.0,
    smooth: float = 20.0,
    close: bool = True,
    elevation: list[float] | None = None,
    elevation_smooth: float = 80.0,
    min_straight: float = 100.0,
) -> Track:
    """Build a track from ``(length_m, radius_m)`` segments.

    Radius 0 means straight; positive turns left, negative right. With ``close`` the
    straight lengths are adjusted slightly so the loop closes. Curvature is smoothed
    over ``smooth`` metres so corners have realistic entries and exits.

    ``elevation`` optionally gives the height (m) at the end of each segment, with the
    lap starting at the last value. Heights are joined linearly along the lap and then
    smoothed over ``elevation_smooth`` metres, so crests and dips get a finite radius.
    """
    if close:
        segments = close_segments(segments, min_straight)
    if elevation is not None and len(elevation) != len(segments):
        raise ValueError("elevation needs one height per segment")
    kappa: list[float] = []
    carry = 0.0
    for length, radius in segments:
        n = round((length + carry) / ds)
        carry += length - n * ds
        # Keep each corner's angle exact after rounding its length to whole steps, so
        # many tight corners don't add up to a heading (and closure) error.
        k_seg = 0.0 if radius == 0 or n == 0 else (length / radius) / (n * ds)
        kappa.extend([k_seg] * n)
    k = np.asarray(kappa)
    if smooth > 0:
        w = max(1, round(smooth / ds))
        kernel = np.ones(w) / w
        k = np.convolve(np.concatenate([k[-w:], k, k[:w]]), kernel, mode="same")[w:-w]
    s = np.arange(len(k)) * ds
    heading = np.cumsum(k) * ds
    x = np.cumsum(np.cos(heading)) * ds
    y = np.cumsum(np.sin(heading)) * ds
    z = None
    if elevation is not None:
        ends = np.cumsum([length for length, _ in segments])
        nodes_s = np.concatenate([[0.0], ends])
        nodes_z = np.concatenate([[elevation[-1]], elevation])
        z = np.interp(s, nodes_s, nodes_z)
        z = _periodic_smooth(z, elevation_smooth, ds)
    return Track(name, s, k, x, y, z)


def _periodic_smooth(values: np.ndarray, window: float, ds: float, passes: int = 3) -> np.ndarray:
    """Moving average on a closed loop, repeated so the result is smooth (near-Gaussian)."""
    w = max(1, round(window / ds))
    kernel = np.ones(w) / w
    out = values
    for _ in range(passes):
        out = np.convolve(np.concatenate([out[-w:], out, out[:w]]), kernel, mode="same")[w:-w]
    return out


def arc(angle_deg: float, radius: float) -> tuple[float, float]:
    """A corner segment: positive angle turns left, negative turns right."""
    return abs(math.radians(angle_deg)) * radius, radius if angle_deg > 0 else -radius


# A generic circuit of about 4.4 km: a long main straight, a slow turn 1, a fast left,
# a long back straight into a hairpin, a chicane and a medium-speed final corner.
# Straights are adjusted slightly by ``close_segments`` so the loop closes.
GENERIC_CIRCUIT = track_from_segments(
    "generic circuit",
    [
        (1000, 0),  # main straight
        arc(90, 60),  # turn 1, slow
        (300, 0),
        arc(60, 250),  # fast left
        (300, 0),
        arc(30, 100),
        (800, 0),  # back straight
        arc(180, 25),  # hairpin
        (300, 0),
        arc(-90, 80),
        (200, 0),
        arc(-30, 40),  # chicane
        arc(30, 40),
        (200, 0),
        arc(90, 150),  # final corner
        (300, 0),
    ],
)


# ---------------------------------------------------------------------------
# Car performance envelope
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class LapCar:
    """What the lap simulator needs, built from a ``DrivetrainCar``."""

    car: DrivetrainCar
    tyre: CombinedSlipTyre
    upshift_rpm: float = 13_500.0
    downshift_rpm: float = 12_500.0  # downshift when the lower gear lands below this

    @cached_property
    def mu(self) -> float:
        return self.tyre.longitudinal.peak()[1]

    @cached_property
    def static_weight(self) -> float:
        return self.car.body.mass * GRAVITY

    def mu_at(self, total_load: float) -> float:
        """Peak friction with tyre load sensitivity, relative to the static load."""
        return self.mu * self.tyre.load_scale(total_load, self.static_weight)

    def with_gearbox(self, gearbox: Gearbox) -> LapCar:
        return replace(self, car=self.car.with_(gearbox=gearbox))


RACE_LAP_CAR = LapCar(RACE_CAR_RWD, RACE_SLICK_COMBINED)


def _normal_load(lc: LapCar, v: float, vert: float = 0.0, cos_theta: float = 1.0) -> float:
    """Total tyre load, N: weight across the slope, the dip or crest term, downforce."""
    b = lc.car.body
    if vert == 0.0 and cos_theta == 1.0:
        weight = b.mass * GRAVITY
    else:
        weight = max(b.mass * (GRAVITY * cos_theta + v * v * vert), 0.0)
    return weight + b.downforce(v)


def _grip_accel(lc: LapCar, v: float, vert: float = 0.0, cos_theta: float = 1.0) -> float:
    """Total tyre grip as an acceleration, m/s^2 (friction circle radius).

    ``vert`` is the vertical curvature of the road (positive in a dip), so a crest
    taken at speed lightens the car and shrinks the friction circle.
    """
    b = lc.car.body
    load = _normal_load(lc, v, vert, cos_theta)
    return lc.mu_at(load) * load / b.mass


def corner_speed_limit(
    lc: LapCar, kappa: float, v_cap: float = 120.0, vert: float = 0.0, cos_theta: float = 1.0
) -> float:
    """Highest steady speed around curvature ``kappa`` (fixed-point iteration).

    Holding speed in a corner needs a little drive force from the rear tyres to beat
    drag, and that uses some of their grip, so the lateral limit is reduced by the
    friction ellipse: ``ay = grip * sqrt(1 - (drag / rear traction)^2)``.
    """
    k = abs(kappa)
    if k < 1e-6:
        return v_cap
    body = lc.car.body
    v = math.sqrt(max(_grip_accel(lc, 0.0, 0.0, cos_theta), 1e-3) / k)
    for _ in range(100):
        drag = body.drag(v) / body.mass
        trac = max(traction_accel_limit(lc, v, drag, vert, cos_theta), 1e-6)
        lateral = _grip_accel(lc, v, vert, cos_theta) * math.sqrt(
            max(0.0, 1.0 - min(1.0, drag / trac) ** 2)
        )
        v_new = math.sqrt(lateral / k)
        if v_new > v_cap:
            return v_cap
        if abs(v_new - v) < 1e-6:
            return v_new
        v = 0.5 * (v + v_new)
    return v


def wheel_drive_force(lc: LapCar, v: float, gear: int) -> float:
    """Full-throttle tractive force at the rear wheels in ``gear``, N (engine limits)."""
    gb, eng, mot = lc.car.gearbox, lc.car.engine, lc.car.motor
    i = gb.total_ratio(gear)
    omega_e = v / lc.car.body.wheel_radius * i
    if omega_e / RPM >= eng.rev_limit:
        return 0.0
    crank = eng.torque(omega_e) + mot.torque(omega_e)
    return gb.efficiency * i * crank / lc.car.body.wheel_radius


def engine_braking_force(lc: LapCar, v: float, gear: int) -> float:
    """Closed-throttle engine drag at the rear wheels in ``gear``, N (positive = slows)."""
    gb, eng = lc.car.gearbox, lc.car.engine
    i = gb.total_ratio(gear)
    return eng.drag_torque * i / gb.efficiency / lc.car.body.wheel_radius


def engine_rpm(lc: LapCar, v: float, gear: int) -> float:
    return v / lc.car.body.wheel_radius * lc.car.gearbox.total_ratio(gear) / RPM


def traction_accel_limit(
    lc: LapCar, v: float, ax: float, vert: float = 0.0, cos_theta: float = 1.0
) -> float:
    """Rear-tyre traction limit as an acceleration, with load transfer to the rear.

    On a slope, dip or crest the rear load is scaled by the change in total load.
    """
    b = lc.car.body
    _, fz_rear = b.axle_loads(v, -ax)
    flat = b.mass * GRAVITY + b.downforce(v)
    if vert == 0.0 and cos_theta == 1.0:
        return lc.mu_at(flat) * fz_rear / b.mass
    load = _normal_load(lc, v, vert, cos_theta)
    return lc.mu_at(load) * fz_rear * (load / flat) / b.mass


# ---------------------------------------------------------------------------
# Lap simulation
# ---------------------------------------------------------------------------


@dataclass
class LapResult:
    track: Track
    v: np.ndarray
    gear: np.ndarray
    rpm: np.ndarray
    ax: np.ndarray  # longitudinal acceleration, m/s^2 (negative = braking)
    ay: np.ndarray  # lateral acceleration, m/s^2
    engine_brake: np.ndarray  # rear-axle engine braking force, N (0 off-throttle only)
    lap_time: float
    upshifts: int
    downshifts: int

    @property
    def top_speed_kmh(self) -> float:
        return float(self.v.max() * 3.6)

    @property
    def time(self) -> np.ndarray:
        dt = self.track.ds / np.maximum(self.v, 1.0)
        return np.concatenate([[0.0], np.cumsum(dt[:-1])])


def simulate_lap(lc: LapCar, track: Track = GENERIC_CIRCUIT) -> LapResult:
    """Run a flying lap and return the speed trace, gears and lap time."""
    n = len(track.s)
    ds = track.ds
    gb = lc.car.gearbox
    body = lc.car.body
    grade_all = track.grade
    vert_all = track.vertical_curvature
    cos_all = 1.0 / np.sqrt(1.0 + grade_all**2)
    sin_all = grade_all * cos_all
    if track.is_flat:
        v_lim = np.array([corner_speed_limit(lc, k) for k in track.curvature])
    else:
        v_lim = np.array(
            [
                _crest_limited_speed(lc, k, vt, c)
                for k, vt, c in zip(track.curvature, vert_all, cos_all, strict=True)
            ]
        )

    # Start the lap at the slowest point so the flying lap wraps cleanly.
    start = int(np.argmin(v_lim))
    order = np.r_[start:n, 0:start]
    vl = v_lim[order]
    kap = track.curvature[order]
    vert = vert_all[order].tolist()
    cos_t = cos_all[order].tolist()
    g_sin = (GRAVITY * sin_all[order]).tolist()

    # Forward pass: acceleration, with gear selection and shift gaps.
    vf = np.empty(n)
    gears = np.empty(n, dtype=int)
    vf[0] = vl[0]
    gear = _gear_for_speed(lc, vf[0])
    gap_left = 0.0  # torque-gap time still to run after an upshift
    upshifts = 0
    for i in range(n - 1):
        v = vf[i]
        gears[i] = gear
        ay = v * v * abs(kap[i])
        grip = max(_grip_accel(lc, v, vert[i], cos_t[i]), 1e-6)
        ellipse = math.sqrt(max(0.0, 1.0 - (ay / grip) ** 2))
        # Speed capped by a corner: drop to the gear the driver would be in (no torque
        # gap, the downshift happens while braking before the corner).
        while gear > 1 and engine_rpm(lc, v, gear - 1) < lc.downshift_rpm:
            gear -= 1
        if engine_rpm(lc, v, gear) >= lc.upshift_rpm and gear < gb.top_gear:
            gear += 1
            upshifts += 1
            gap_left = gb.shift_time
        gears[i] = gear
        drag = body.drag(v) / body.mass
        power = wheel_drive_force(lc, v, gear) / body.mass
        drive = min(power, traction_accel_limit(lc, v, power, vert[i], cos_t[i]) * ellipse)
        # During a torque gap there is no drive; use the share of this step it covers.
        step_time = ds / max(v, 1.0)
        no_drive = min(gap_left, step_time) / step_time
        gap_left = max(0.0, gap_left - step_time)
        ax = drive * (1.0 - no_drive) - drag - g_sin[i]
        vf[i + 1] = min(vl[i + 1], math.sqrt(max(v * v + 2 * ax * ds, 1.0)))
    gears[-1] = gear

    # Backward pass: braking from the far end.
    vb = np.empty(n)
    vb[-1] = vf[-1]
    for i in range(n - 1, 0, -1):
        v = vb[i]
        ay = v * v * abs(kap[i])
        grip = _grip_accel(lc, v, vert[i], cos_t[i])
        ellipse = math.sqrt(max(0.0, 1.0 - (ay / grip) ** 2)) if grip > 0 else 0.0
        # Travelling from i-1 to i: uphill (g_sin > 0) helps the brakes.
        decel = max(grip * ellipse + body.drag(v) / body.mass + g_sin[i], 0.0)
        vb[i - 1] = min(vl[i - 1], math.sqrt(v * v + 2 * decel * ds))

    v = np.minimum(vf, vb)

    # Gears along the final trace: upshift at upshift_rpm, downshift as early as the
    # lower gear allows when braking.
    gear_trace = np.empty(n, dtype=int)
    gear = _gear_for_speed(lc, v[0])
    downshifts = 0
    ups = 0
    for i in range(n):
        braking = i > 0 and v[i] < v[i - 1]
        if engine_rpm(lc, v[i], gear) >= lc.upshift_rpm and gear < gb.top_gear and not braking:
            gear += 1
            ups += 1
        while braking and gear > 1 and engine_rpm(lc, v[i], gear - 1) < lc.downshift_rpm:
            gear -= 1
            downshifts += 1
        gear_trace[i] = gear

    ax = np.empty(n)
    ax[:-1] = (v[1:] ** 2 - v[:-1] ** 2) / (2 * ds)
    ax[-1] = ax[-2]
    ay = v**2 * np.abs(kap)
    rpm = np.array([engine_rpm(lc, vi, g) for vi, g in zip(v, gear_trace, strict=True)])
    eb = np.array(
        [
            engine_braking_force(lc, vi, g) if a < -0.5 else 0.0
            for vi, g, a in zip(v, gear_trace, ax, strict=True)
        ]
    )
    lap_time = float(np.sum(ds / np.maximum(v, 1.0)))

    # Rotate back to the track's own start line.
    back = np.argsort(order)
    return LapResult(
        track=track,
        v=v[back],
        gear=gear_trace[back],
        rpm=rpm[back],
        ax=ax[back],
        ay=ay[back],
        engine_brake=eb[back],
        lap_time=lap_time,
        upshifts=ups,
        downshifts=downshifts,
    )


def _crest_limited_speed(lc: LapCar, kappa: float, vert: float, cos_theta: float) -> float:
    """Corner limit on a 3D road, also capped where a crest would lift the car off.

    Over a crest (``vert < 0``) the weight term ``g cos - v^2 |vert|`` falls to zero at
    ``v = sqrt(g cos / |vert|)``; keep the tyres loaded by staying 10 % below that, unless
    downforce alone holds the car down.
    """
    v = corner_speed_limit(lc, kappa, vert=vert, cos_theta=cos_theta)
    if vert < 0:
        v_float = math.sqrt(GRAVITY * cos_theta / -vert)
        b = lc.car.body
        if b.downforce(v_float) < 0.25 * b.mass * GRAVITY:
            v = min(v, 0.9 * v_float)
    return v


def _gear_for_speed(lc: LapCar, v: float) -> int:
    gb = lc.car.gearbox
    for g in range(1, gb.top_gear + 1):
        if engine_rpm(lc, v, g) < lc.upshift_rpm:
            return g
    return gb.top_gear


# ---------------------------------------------------------------------------
# Gear ratio design
# ---------------------------------------------------------------------------


def design_gearbox(
    base: Gearbox,
    v_first_kmh: float,
    v_top_kmh: float,
    rev_limit: float,
    wheel_radius: float,
    progression: float = 0.0,
) -> Gearbox:
    """Gear ratios from the speed reached on the limiter in first and top gear.

    ``progression = 0`` spaces ratios geometrically (equal rpm drop per shift).
    Positive values close up the top gears, the usual racing choice because drag
    makes speed hardest to gain at the top.
    """
    n = base.top_gear
    omega = rev_limit * RPM
    total_first = omega / (v_first_kmh / 3.6 / wheel_radius)
    total_top = omega / (v_top_kmh / 3.6 / wheel_radius)
    idx = np.linspace(0.0, 1.0, n)
    warped = idx + progression * idx * (1 - idx)
    totals = total_first * (total_top / total_first) ** warped
    final = base.final_drive
    return replace(base, ratios=tuple(float(t / final) for t in totals))


@dataclass
class GearingPoint:
    v_first_kmh: float
    v_top_kmh: float
    progression: float
    lap_time: float


def optimise_gearing(
    lc: LapCar = RACE_LAP_CAR,
    track: Track = GENERIC_CIRCUIT,
    v_first=(80, 95, 110, 125),
    v_top=(320, 335, 350, 365, 380),
    progression=(-0.2, 0.0, 0.2, 0.4),
) -> tuple[GearingPoint, list[GearingPoint]]:
    """Grid search over first-gear speed, top speed and ratio progression."""
    eng, r = lc.car.engine, lc.car.body.wheel_radius
    points = []
    for v1 in v_first:
        for vt in v_top:
            for p in progression:
                gb = design_gearbox(lc.car.gearbox, v1, vt, eng.rev_limit, r, p)
                res = simulate_lap(lc.with_gearbox(gb), track)
                points.append(GearingPoint(v1, vt, p, res.lap_time))
    return min(points, key=lambda q: q.lap_time), points
