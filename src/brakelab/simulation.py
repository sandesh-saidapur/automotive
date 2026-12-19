"""Time-domain simulation of a straight-line emergency stop."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

import numpy as np

from brakelab.controllers import BrakeController, Measurement
from brakelab.tyre import MagicFormulaTyre
from brakelab.vehicle import QuarterCar

LOCK_SLIP = 0.9  # slip above this counts as a locked wheel


@dataclass(frozen=True)
class SimConfig:
    """Numerical settings.

    Attributes:
        plant_dt: Integration step of the vehicle model, s. The wheel dynamics are
            stiff at low speed, so this is kept small.
        control_dt: Control period of the brake ECU, s.
        stop_speed: Simulation ends below this speed, m/s. The last bit of distance
            is added analytically from the final deceleration.
        max_time: Safety limit on simulated time, s.
        speed_noise_std: Standard deviation of noise on the vehicle speed the
            controller sees, m/s.
        seed: Random seed for the noise.
    """

    plant_dt: float = 1e-4
    control_dt: float = 1e-3
    stop_speed: float = 1.0
    max_time: float = 60.0
    speed_noise_std: float = 0.0
    seed: int = 0


@dataclass
class SimResult:
    """Logged signals (sampled every control period) and summary metrics."""

    controller: str
    surface: str
    initial_speed: float
    t: np.ndarray
    v: np.ndarray
    wheel_v: np.ndarray  # wheel circumferential speed omega*R, m/s
    slip: np.ndarray
    mu: np.ndarray
    torque_cmd: np.ndarray
    torque: np.ndarray
    distance: np.ndarray
    stopping_distance: float
    stopping_time: float

    @property
    def mean_deceleration(self) -> float:
        """Average deceleration over the stop, in g."""
        return self.initial_speed / self.stopping_time / 9.81

    @property
    def locked_fraction(self) -> float:
        """Share of the stop above 3 m/s spent with a locked wheel.

        The last few metres are left out because ABS hands control back to the
        driver below walking pace, as production systems do.
        """
        moving = self.v > 3.0
        if not moving.any():
            return 0.0
        return float(np.mean(self.slip[moving] > LOCK_SLIP))

    @property
    def mean_slip(self) -> float:
        return float(np.mean(self.slip))


def simulate(
    car: QuarterCar,
    tyre: MagicFormulaTyre,
    controller: BrakeController,
    initial_speed: float,
    driver_demand: float | None = None,
    config: SimConfig | None = None,
) -> SimResult:
    """Simulate a full brake application from ``initial_speed`` (m/s) to standstill.

    The driver steps on the brake at t = 0 with ``driver_demand`` (defaults to the
    maximum brake torque, a panic stop). The controller may reduce it.
    """
    cfg = config or SimConfig()
    demand = car.max_brake_torque if driver_demand is None else driver_demand
    rng = random.Random(cfg.seed)
    controller.reset()

    substeps = max(1, round(cfg.control_dt / cfg.plant_dt))
    dt = cfg.control_dt / substeps
    fz = car.normal_load
    r = car.wheel_radius

    v = initial_speed
    omega = initial_speed / r
    torque = 0.0
    x = 0.0
    t = 0.0
    last_decel = 0.0

    log: dict[str, list[float]] = {
        k: [] for k in ("t", "v", "wheel_v", "slip", "mu", "torque_cmd", "torque", "distance")
    }

    while v > cfg.stop_speed and t < cfg.max_time:
        measured_v = v + (rng.gauss(0.0, cfg.speed_noise_std) if cfg.speed_noise_std else 0.0)
        meas = Measurement(t, measured_v, omega, r, demand)
        cmd = min(max(controller.command(meas, cfg.control_dt), 0.0), car.max_brake_torque)

        for _ in range(substeps):
            slip = min(max((v - omega * r) / max(v, 0.1), 0.0), 1.0)
            mu = tyre.friction(slip)
            fx = mu * fz

            # Brake actuator: first-order lag with a rate limit.
            dtorque = (cmd - torque) / car.actuator_tau
            dtorque = max(-car.actuator_rate_limit, min(car.actuator_rate_limit, dtorque))
            torque = max(0.0, torque + dtorque * dt)

            accel = -(fx + car.drag_force(v)) / car.mass
            alpha = (fx * r - torque) / car.wheel_inertia

            x += v * dt
            v = max(0.0, v + accel * dt)
            omega = max(0.0, omega + alpha * dt)
            # A wheel cannot spin faster than free rolling while braking.
            omega = min(omega, v / r)
            t += dt
            last_decel = -accel

        log["t"].append(t)
        log["v"].append(v)
        log["wheel_v"].append(omega * r)
        log["slip"].append(slip)
        log["mu"].append(mu)
        log["torque_cmd"].append(cmd)
        log["torque"].append(torque)
        log["distance"].append(x)

    # Remaining distance and time from stop_speed to 0 at the last deceleration.
    if v > 0 and last_decel > 0:
        x += v * v / (2 * last_decel)
        t += v / last_decel

    arrays = {k: np.asarray(vals) for k, vals in log.items()}
    return SimResult(
        controller=controller.name,
        surface=tyre.name,
        initial_speed=initial_speed,
        stopping_distance=x,
        stopping_time=t,
        **arrays,
    )


def ideal_stopping_distance(
    initial_speed: float, mu: float, car: QuarterCar | None = None
) -> float:
    """Best possible stopping distance at constant friction ``mu``, in m.

    Without a car this is the textbook ``v^2 / (2 mu g)``. With a car, aerodynamic
    drag is included: for ``dv/dt = -(a + c v^2)`` with ``a = mu g`` and
    ``c = 0.5 rho CdA / m`` the distance is ``ln(1 + c v0^2 / a) / (2c)``.
    """
    a = mu * 9.81
    if car is None or car.drag_area == 0:
        return initial_speed**2 / (2 * a)
    c = car.drag_force(1.0) / car.mass
    return math.log1p(c * initial_speed**2 / a) / (2 * c)


def kmh(speed_kmh: float) -> float:
    """Convert km/h to m/s."""
    return speed_kmh / 3.6


__all__ = ["SimConfig", "SimResult", "simulate", "ideal_stopping_distance", "kmh"]
