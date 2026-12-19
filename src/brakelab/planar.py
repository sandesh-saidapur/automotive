"""Single-track (bicycle) model: braking while turning.

Phase 2b of BrakeLab. The car can now yaw and slide sideways. Each axle is one
lumped tyre (left and right combined), so lateral load transfer and individual
wheels arrive later with a full 7-DOF model.

States, in the car's body frame:

* ``u``, ``v``   longitudinal and lateral speed, m/s
* ``r``          yaw rate, rad/s
* ``wf``, ``wr`` front and rear axle wheel speeds, rad/s
* ``X``, ``Y``, ``psi``  position and heading on the ground, for the path plot

Equations (forces in the body frame, ``Fb`` = braking force along the wheel, ``Fy`` =
lateral force across it, front wheel steered by ``delta``):

    m (du/dt - v r) = -Fbf cos(delta) - Fyf sin(delta) - Fbr - drag
    m (dv/dt + u r) = -Fbf sin(delta) + Fyf cos(delta) + Fyr
    Iz dr/dt        = a (-Fbf sin(delta) + Fyf cos(delta)) - b Fyr

Slip angles: ``alpha_f = delta - atan((v + a r) / u)``, ``alpha_r = -atan((v - b r) / u)``.
Longitudinal load transfer, downforce and drag come from ``TwoAxleCar``.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ROAD_CAR_2AXLE,
    AxleMeasurement,
    BrakeSystem,
    TwoAxleCar,
    _actuate,
)
from brakelab.tyre import CombinedSlipTyre
from brakelab.vehicle import GRAVITY

SteeringFn = Callable[[float], float]  # time (s) -> road-wheel angle (rad)


@dataclass(frozen=True)
class PlanarCar:
    """A ``TwoAxleCar`` plus what the planar model needs.

    Attributes:
        body: Mass, geometry, aero and brakes.
        yaw_inertia: Moment of inertia about the vertical axis, kg*m^2.
        rear_cornering_factor: How much stiffer the rear tyres are in cornering than
            the front (wider rear tyres, toe-in, roll-steer). Above 1 makes the car
            understeer, which keeps it stable. A plain single-track model with
            identical tyres sits right at neutral steer.
    """

    body: TwoAxleCar
    yaw_inertia: float
    rear_cornering_factor: float = 1.3

    @property
    def name(self) -> str:
        return self.body.name


ROAD_CAR_PLANAR = PlanarCar(ROAD_CAR_2AXLE, yaw_inertia=2600.0, rear_cornering_factor=1.4)
RACE_CAR_PLANAR = PlanarCar(RACE_CAR_2AXLE, yaw_inertia=1100.0, rear_cornering_factor=1.15)


@dataclass
class ConstantPedal(BrakeSystem):
    """Pedal ramps to a fixed torque at ``start_time``, split by a fixed balance.

    Used for the stability map: no driver correction, no ABS, as on an F1 car.
    """

    total_torque: float
    balance: float
    start_time: float = 0.0
    ramp_time: float = 0.15
    name: str = "constant pedal"

    def command(self, m: AxleMeasurement, dt: float) -> tuple[float, float]:
        if m.time < self.start_time:
            return 0.0, 0.0
        level = min(1.0, (m.time - self.start_time) / self.ramp_time) * self.total_torque
        return self.balance * level, (1 - self.balance) * level


@dataclass
class DelayedSystem(BrakeSystem):
    """Wraps any brake system so it only acts from ``start_time`` on."""

    inner: BrakeSystem
    start_time: float
    name: str = field(default="", init=False)

    def __post_init__(self) -> None:
        self.name = self.inner.name

    def reset(self) -> None:
        self.inner.reset()

    def command(self, m: AxleMeasurement, dt: float) -> tuple[float, float]:
        if m.time < self.start_time:
            return 0.0, 0.0
        return self.inner.command(m, dt)


@dataclass
class PlanarResult:
    system: str
    surface: str
    t: np.ndarray
    u: np.ndarray
    v: np.ndarray
    r: np.ndarray
    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    delta: np.ndarray
    slip_front: np.ndarray
    slip_rear: np.ndarray
    alpha_front: np.ndarray
    alpha_rear: np.ndarray
    lat_accel: np.ndarray
    long_decel: np.ndarray

    @property
    def sideslip_deg(self) -> np.ndarray:
        """Body slip angle beta = atan(v / u), degrees. Large beta means the car slides."""
        return np.degrees(np.arctan2(self.v, np.maximum(self.u, 0.1)))

    @property
    def max_sideslip_deg(self) -> float:
        return float(np.max(np.abs(self.sideslip_deg)))

    def spun(self, limit_deg: float = 15.0) -> bool:
        return self.max_sideslip_deg > limit_deg

    @property
    def heading_change_deg(self) -> float:
        return float(np.degrees(self.psi[-1] - self.psi[0]))


def simulate_planar(
    car: PlanarCar,
    tyre: CombinedSlipTyre,
    system: BrakeSystem,
    initial_speed: float,
    steering: SteeringFn,
    hold_speed_until: float = 0.0,
    duration: float = 6.0,
    min_speed: float = 3.0,
    plant_dt: float = 1e-4,
    control_dt: float = 1e-3,
) -> PlanarResult:
    """Simulate the car from straight running at ``initial_speed`` (m/s).

    Before ``hold_speed_until`` the engine is assumed to hold speed (longitudinal
    acceleration forced to zero), so the car can settle into a steady corner before
    braking starts.
    """
    body = car.body
    system.reset()
    substeps = max(1, round(control_dt / plant_dt))
    dt = control_dt / substeps
    rr = body.wheel_radius
    a, b = body.cg_to_front, body.cg_to_rear
    m = body.mass
    fz0_f, fz0_r = body.axle_loads(0.0, 0.0)
    kp = tyre.slip_peak

    u, v, r = initial_speed, 0.0, 0.0
    wf = wr = u / rr
    tq_f = tq_r = 0.0
    px = py = psi = 0.0
    ax_prev = 0.0  # longitudinal deceleration, for load transfer
    t = 0.0
    keys = (
        "t", "u", "v", "r", "x", "y", "psi", "delta", "slip_front", "slip_rear",
        "alpha_front", "alpha_rear", "lat_accel", "long_decel",
    )  # fmt: skip
    log: dict[str, list[float]] = {k: [] for k in keys}

    while t < duration and u > min_speed:
        meas = AxleMeasurement(t, u, wf, wr, rr)
        cmd_f, cmd_r = system.command(meas, control_dt)
        delta = steering(t)
        cd, sd = math.cos(delta), math.sin(delta)

        for _ in range(substeps):
            fz_f, fz_r = body.axle_loads(u, ax_prev)
            # Wheel-frame velocities and slips.
            uwf = u * cd + (v + a * r) * sd
            uwr = u
            s_f = min(max((uwf - wf * rr) / max(uwf, 0.1), 0.0), 1.0)
            s_r = min(max((uwr - wr * rr) / max(uwr, 0.1), 0.0), 1.0)
            al_f = delta - math.atan2(v + a * r, u)
            al_r = math.atan(car.rear_cornering_factor * math.tan(-math.atan2(v - b * r, u)))
            fb_f, fy_f = tyre.forces(s_f, al_f, fz_f, fz0_f, kp)
            fb_r, fy_r = tyre.forces(s_r, al_r, fz_r, fz0_r, kp)

            tq_f = _actuate(tq_f, min(max(cmd_f, 0.0), body.max_brake_torque_front), body, dt)
            tq_r = _actuate(tq_r, min(max(cmd_r, 0.0), body.max_brake_torque_rear), body, dt)

            fx_body = -fb_f * cd - fy_f * sd - fb_r - body.drag(u)
            fy_body = -fb_f * sd + fy_f * cd + fy_r
            mz = a * (-fb_f * sd + fy_f * cd) - b * fy_r

            du = fx_body / m + v * r
            if t < hold_speed_until:
                du = 0.0
            dv = fy_body / m - u * r
            dr = mz / car.yaw_inertia

            u += du * dt
            v += dv * dt
            r += dr * dt
            wf = min(max(0.0, wf + (fb_f * rr - tq_f) / body.axle_inertia * dt), max(uwf, 0) / rr)
            wr = min(max(0.0, wr + (fb_r * rr - tq_r) / body.axle_inertia * dt), max(uwr, 0) / rr)
            px += (u * math.cos(psi) - v * math.sin(psi)) * dt
            py += (u * math.sin(psi) + v * math.cos(psi)) * dt
            psi += r * dt
            ax_prev = max(0.0, -(du - v * r)) if t >= hold_speed_until else 0.0
            t += dt

        lat = dv + u * r
        for k, val in zip(
            keys,
            (t, u, v, r, px, py, psi, delta, s_f, s_r, al_f, al_r, lat, ax_prev),
            strict=True,
        ):
            log[k].append(val)

    arrays = {k: np.asarray(vals) for k, vals in log.items()}
    return PlanarResult(system=system.name, surface=tyre.name, **arrays)


def steady_steer_for_radius(car: PlanarCar, radius: float) -> float:
    """Kinematic (Ackermann) road-wheel angle for a turn radius, rad: L / R."""
    return car.body.wheelbase / radius


def lateral_g(result: PlanarResult) -> np.ndarray:
    return result.lat_accel / GRAVITY


__all__ = [
    "ConstantPedal",
    "DelayedSystem",
    "PlanarCar",
    "PlanarResult",
    "RACE_CAR_PLANAR",
    "ROAD_CAR_PLANAR",
    "lateral_g",
    "simulate_planar",
    "steady_steer_for_radius",
]
