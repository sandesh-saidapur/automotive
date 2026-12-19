"""Longitudinal drivetrain simulation: engine to rear tyres, with shifts.

Phase 3 of BrakeLab. A rear-wheel-drive car accelerating in a straight line:

    engine + motor  ->  clutch  ->  gearbox (ratio i)  ->  drive shafts (spring k,
    damper c)  ->  differential  ->  left and right rear wheels  ->  tyres  ->  car

States:

* ``omega_e``  engine speed (only free while the clutch is open during a shift)
* ``omega_g``  gearbox output speed (diff input side of the shafts)
* ``twist``    drive shaft wind-up, rad
* ``omega_l``, ``omega_r``  rear wheel speeds
* ``u``        vehicle speed

When the clutch is closed the engine is locked to the gearbox, so engine and
gearbox move as one inertia ``J_g + J_e * i^2``:

    (J_g + J_e i^2) d(omega_g)/dt = eta * i * T_engine - T_shaft
    T_shaft = k * twist + c * (omega_g - omega_diff)
    J_w d(omega_wheel)/dt = T_wheel - Fx * R
    m du/dt = Fx_left + Fx_right - drag

A conventional shift opens the clutch for ``shift_time``: no engine torque reaches
the wheels, the shafts unwind, then torque returns in the new gear and the shafts
ring. The engine is re-synchronised to the new gear when the clutch closes (the
clutch absorbs the speed difference). Front wheels roll freely.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from brakelab.powertrain import (
    LSD,
    NO_MOTOR,
    RACE_ENGINE,
    RACE_GEARBOX,
    RACE_MGUK,
    RACE_SHAFT,
    ROAD_ENGINE,
    ROAD_GEARBOX,
    ROAD_SHAFT,
    RPM,
    Differential,
    DriveShaft,
    Engine,
    Gearbox,
    Motor,
)
from brakelab.two_axle import RACE_CAR_2AXLE, ROAD_CAR_2AXLE, TwoAxleCar
from brakelab.tyre import DRY_ASPHALT, RACE_SLICK, MagicFormulaTyre


@dataclass(frozen=True)
class DrivetrainCar:
    """A car body plus its powertrain."""

    body: TwoAxleCar
    engine: Engine
    motor: Motor
    gearbox: Gearbox
    shaft: DriveShaft
    diff: Differential
    wheel_inertia: float  # one rear wheel with hub and disc, kg*m^2

    @property
    def name(self) -> str:
        return self.body.name

    def with_(self, **changes) -> DrivetrainCar:
        from dataclasses import replace

        return replace(self, **changes)


ROAD_CAR_RWD = DrivetrainCar(
    ROAD_CAR_2AXLE, ROAD_ENGINE, NO_MOTOR, ROAD_GEARBOX, ROAD_SHAFT, LSD, wheel_inertia=1.2
)
RACE_CAR_RWD = DrivetrainCar(
    RACE_CAR_2AXLE, RACE_ENGINE, RACE_MGUK, RACE_GEARBOX, RACE_SHAFT, LSD, wheel_inertia=1.0
)


def drive_slip(wheel_speed: float, radius: float, u: float) -> float:
    """Signed longitudinal slip: positive when driving (wheel faster than road)."""
    vw = wheel_speed * radius
    return (vw - u) / max(abs(u), abs(vw), 1.0)


def tyre_force(tyre: MagicFormulaTyre, slip: float, fz: float) -> float:
    """Signed tyre force from signed slip (symmetric curve)."""
    return (1 if slip >= 0 else -1) * tyre.friction(min(abs(slip), 1.0)) * fz


@dataclass
class DrivetrainResult:
    car: str
    t: np.ndarray
    u: np.ndarray
    gear: np.ndarray
    engine_rpm: np.ndarray
    shaft_torque: np.ndarray
    wheel_torque_left: np.ndarray
    wheel_torque_right: np.ndarray
    slip_left: np.ndarray
    slip_right: np.ndarray
    accel: np.ndarray
    distance: np.ndarray
    throttle: np.ndarray
    force_left: np.ndarray
    force_right: np.ndarray
    shift_times: list[float]

    def mean_yaw_moment(self, track: float = 1.6) -> float:
        """Average yaw moment from unequal rear tyre forces, N*m (positive: turns left)."""
        return float(np.mean((self.force_right - self.force_left) * track / 2))

    def time_between(self, v0: float, v1: float) -> float:
        """Time from speed ``v0`` to ``v1`` (m/s), interpolated."""
        return float(np.interp(v1, self.u, self.t) - np.interp(v0, self.u, self.t))

    def distance_between(self, v0: float, v1: float) -> float:
        return float(np.interp(v1, self.u, self.distance) - np.interp(v0, self.u, self.distance))


def simulate_acceleration(
    car: DrivetrainCar,
    tyre_left: MagicFormulaTyre,
    tyre_right: MagicFormulaTyre | None = None,
    initial_speed: float = 3.0,
    target_speed: float = 80.0,
    upshift_rpm: float | None = None,
    slip_limit: float | None = 0.12,
    max_time: float = 40.0,
    plant_dt: float = 5e-5,
    log_every: float = 1e-3,
) -> DrivetrainResult:
    """Full-throttle acceleration from a rolling start in first gear.

    Upshifts happen when engine speed reaches ``upshift_rpm`` (default: 98% of the
    rev limit). Different tyres left and right give a split-grip surface.

    ``slip_limit`` models a driver (or traction control) easing the throttle when
    the faster rear wheel spins past that slip. ``None`` keeps full throttle.
    """
    tyre_right = tyre_right or tyre_left
    body, eng, mot, gb, sh, diff = (
        car.body, car.engine, car.motor, car.gearbox, car.shaft, car.diff,
    )  # fmt: skip
    shift_at = (upshift_rpm or 0.98 * eng.rev_limit) * RPM
    radius = body.wheel_radius
    jw = car.wheel_inertia
    dt = plant_dt

    gear = 1
    u = initial_speed
    omega_l = omega_r = u / radius
    omega_g = u / radius
    omega_e = omega_g * gb.total_ratio(gear)
    twist = 0.0
    accel = 0.0
    x = t = 0.0
    shifting_until = -1.0
    throttle = 1.0
    next_log = 0.0
    shift_times: list[float] = []
    keys = (
        "t", "u", "gear", "engine_rpm", "shaft_torque", "wheel_torque_left",
        "wheel_torque_right", "slip_left", "slip_right", "accel", "distance", "throttle",
        "force_left", "force_right",
    )  # fmt: skip
    log: dict[str, list[float]] = {k: [] for k in keys}

    while u < target_speed and t < max_time:
        i = gb.total_ratio(gear)
        engaged = t >= shifting_until

        # Gear change decision (only when engaged and not in top gear).
        if engaged and omega_e >= shift_at and gear < gb.top_gear:
            gear += 1
            shift_times.append(t)
            shifting_until = t + gb.shift_time
            i = gb.total_ratio(gear)
            engaged = gb.shift_time <= 0.0
            if engaged:  # seamless: engine speed follows the new ratio at once
                omega_e = omega_g * i

        omega_diff = 0.5 * (omega_l + omega_r)
        t_shaft = sh.stiffness * twist + sh.damping * (omega_g - omega_diff)

        # Loads: acceleration moves load to the rear (negative "deceleration").
        _, fz_rear = body.axle_loads(u, -accel)
        fz_wheel = 0.5 * fz_rear
        s_l = drive_slip(omega_l, radius, u)
        s_r = drive_slip(omega_r, radius, u)
        fx_l = tyre_force(tyre_left, s_l, fz_wheel)
        fx_r = tyre_force(tyre_right, s_r, fz_wheel)

        # Differential split.
        lock = diff.locking_torque(t_shaft, omega_l - omega_r)
        tq_l = 0.5 * t_shaft - lock
        tq_r = 0.5 * t_shaft + lock

        if engaged:
            if omega_e != omega_g * i:  # clutch just closed: re-synchronise
                omega_e = omega_g * i
            if slip_limit is not None:
                excess = max(s_l, s_r) - slip_limit
                target = min(1.0, max(0.0, 1.0 - 8.0 * excess))
                throttle += (target - throttle) * min(1.0, dt / 0.05)  # 50 ms response
            crank = eng.torque(omega_e, throttle) + mot.torque(omega_e, throttle)
            j_eff = gb.output_inertia + eng.inertia * i * i
            d_omega_g = (gb.efficiency * i * crank - t_shaft) / j_eff
            omega_g += d_omega_g * dt
            omega_e = omega_g * i
        else:
            omega_g += (-t_shaft / gb.output_inertia) * dt
            omega_e += (-eng.drag_torque / eng.inertia) * dt  # engine coasts down

        twist += (omega_g - omega_diff) * dt
        omega_l += (tq_l - fx_l * radius) / jw * dt
        omega_r += (tq_r - fx_r * radius) / jw * dt
        accel = (fx_l + fx_r - body.drag(u)) / body.mass
        x += u * dt
        u += accel * dt
        t += dt

        if t >= next_log:
            next_log += log_every
            for k, val in zip(
                keys,
                (
                    t,
                    u,
                    gear,
                    omega_e / RPM,
                    t_shaft,
                    tq_l,
                    tq_r,
                    s_l,
                    s_r,
                    accel,
                    x,
                    throttle,
                    fx_l,
                    fx_r,
                ),
                strict=True,
            ):
                log[k].append(val)

    arrays = {k: np.asarray(v) for k, v in log.items()}
    return DrivetrainResult(car=car.name, shift_times=shift_times, **arrays)


# Convenience for scenarios and tests.
ROAD_TYRE = DRY_ASPHALT
RACE_TYRE = RACE_SLICK
