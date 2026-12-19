"""Two-axle straight-line braking model with load transfer, aerodynamics and brake heat.

Phase 2 of BrakeLab. Compared with the quarter car it adds:

* **Load transfer.** Braking pitches load onto the front axle:
  ``dFz = m * a * h / L``. The front can take more brake torque, the rear less.
* **Aerodynamics.** Downforce ``0.5 * rho * ClA * v^2`` adds grip that grows with the
  square of speed and is split between the axles by the aero balance. Drag slows
  the car on its own.
* **Brake balance.** The share of brake torque sent to the front axle. The ideal
  balance matches the front share of total load, so it moves as speed (downforce)
  and deceleration (load transfer) change. F1 drivers adjust "brake migration" for
  exactly this reason.
* **Brake temperature.** Each axle has a lumped disc temperature that limits how much
  torque the brake can make (see ``thermal.py``).

States: speed ``v``, front and rear axle wheel speeds, front and rear brake torques
(after actuator lag), and front and rear disc temperatures. Each axle is a lumped
pair of wheels. Pitch dynamics are quasi-static: load transfer follows the
deceleration of the previous integration step.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from brakelab.controllers import BrakeController, Measurement
from brakelab.thermal import (
    CARBON_FRONT,
    CARBON_REAR,
    ROAD_IRON_FRONT,
    ROAD_IRON_REAR,
    BrakeThermal,
)
from brakelab.tyre import MagicFormulaTyre
from brakelab.vehicle import AIR_DENSITY, GRAVITY

# ---------------------------------------------------------------------------
# Vehicle
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class TwoAxleCar:
    """Parameters of a two-axle car.

    Attributes:
        name: Label.
        mass: Total mass, kg.
        wheelbase: Distance between axles, m.
        cg_to_front: Distance from the centre of gravity to the front axle, m.
        cg_height: Height of the centre of gravity, m.
        wheel_radius: Rolling radius, m (same front and rear).
        axle_inertia: Rotating inertia of one axle's two wheels and discs, kg*m^2.
        max_brake_torque_front: Most torque the front brakes can make at nominal
            friction, N*m.
        max_brake_torque_rear: Same for the rear, N*m.
        actuator_tau: Brake actuator time constant, s.
        actuator_rate_limit: Largest torque change per second, N*m/s.
        drag_area: Drag coefficient times frontal area, m^2.
        lift_area: Downforce coefficient times frontal area, m^2 (0 for no downforce).
        aero_balance: Share of downforce on the front axle.
        thermal_front: Front brake thermal model.
        thermal_rear: Rear brake thermal model.
    """

    name: str
    mass: float
    wheelbase: float
    cg_to_front: float
    cg_height: float
    wheel_radius: float
    axle_inertia: float
    max_brake_torque_front: float
    max_brake_torque_rear: float
    actuator_tau: float
    actuator_rate_limit: float
    drag_area: float
    lift_area: float
    aero_balance: float
    thermal_front: BrakeThermal
    thermal_rear: BrakeThermal

    @property
    def cg_to_rear(self) -> float:
        return self.wheelbase - self.cg_to_front

    def downforce(self, v: float) -> float:
        return 0.5 * AIR_DENSITY * self.lift_area * v * v

    def drag(self, v: float) -> float:
        return 0.5 * AIR_DENSITY * self.drag_area * v * v

    def axle_loads(self, v: float, decel: float) -> tuple[float, float]:
        """Front and rear normal loads in N at speed ``v`` and deceleration ``decel``."""
        weight = self.mass * GRAVITY
        transfer = self.mass * decel * self.cg_height / self.wheelbase
        df = self.downforce(v)
        front = weight * self.cg_to_rear / self.wheelbase + transfer + df * self.aero_balance
        rear = weight * self.cg_to_front / self.wheelbase - transfer + df * (1 - self.aero_balance)
        return max(front, 0.0), max(rear, 0.0)


# A 1600 kg road car with front-biased weight and no meaningful downforce.
ROAD_CAR_2AXLE = TwoAxleCar(
    name="road car",
    mass=1600.0,
    wheelbase=2.8,
    cg_to_front=1.2,
    cg_height=0.55,
    wheel_radius=0.31,
    axle_inertia=2.4,
    max_brake_torque_front=4500.0,
    max_brake_torque_rear=2200.0,
    actuator_tau=0.01,
    actuator_rate_limit=60_000.0,
    drag_area=0.65,
    lift_area=0.0,
    aero_balance=0.5,
    thermal_front=ROAD_IRON_FRONT,
    thermal_rear=ROAD_IRON_REAR,
)

# An open-wheel race car in the spirit of current F1: about 800 kg with driver,
# heavy downforce, carbon brakes. Representative numbers, not any team's data.
RACE_CAR_2AXLE = TwoAxleCar(
    name="race car",
    mass=800.0,
    wheelbase=3.6,
    cg_to_front=1.98,
    cg_height=0.30,
    wheel_radius=0.36,
    axle_inertia=2.0,
    max_brake_torque_front=9000.0,
    max_brake_torque_rear=6000.0,
    actuator_tau=0.005,
    actuator_rate_limit=200_000.0,
    drag_area=1.1,
    lift_area=4.0,
    aero_balance=0.42,
    thermal_front=CARBON_FRONT,
    thermal_rear=CARBON_REAR,
)


def ideal_brake_balance(car: TwoAxleCar, tyre: MagicFormulaTyre, v: float) -> float:
    """Front brake share that brings both axles to peak grip at the same time.

    At the limit both axles run at peak friction, so deceleration is
    ``(mu * (m g + downforce) + drag) / m``. The ideal front share of brake force is
    then the front share of normal load at that deceleration.
    """
    _, mu = tyre.peak()
    decel = (mu * (car.mass * GRAVITY + car.downforce(v)) + car.drag(v)) / car.mass
    front, rear = car.axle_loads(v, decel)
    return front / (front + rear)


def ideal_brake_balance_load_sensitive(car: TwoAxleCar, tyre, v: float) -> float:
    """Ideal front brake share when tyre friction drops with load (phase 2b).

    ``tyre`` is a ``CombinedSlipTyre``. With load sensitivity the more heavily loaded
    axle has a lower friction coefficient, so the ideal balance is the front share of
    braking *force* rather than of load. Solved by fixed-point iteration on the
    deceleration.
    """
    _, mu = tyre.longitudinal.peak()
    fz0_f, fz0_r = car.axle_loads(0.0, 0.0)
    decel = mu * GRAVITY
    for _ in range(50):
        f, r = car.axle_loads(v, decel)
        bf = mu * tyre.load_scale(f, fz0_f) * f
        br = mu * tyre.load_scale(r, fz0_r) * r
        decel = (bf + br + car.drag(v)) / car.mass
    return bf / (bf + br)


# ---------------------------------------------------------------------------
# Brake systems (what decides front and rear torque)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class AxleMeasurement:
    time: float
    speed: float
    wheel_speed_front: float
    wheel_speed_rear: float
    wheel_radius: float

    def slip(self, wheel_speed: float) -> float:
        v = max(self.speed, 0.1)
        return min(max((v - wheel_speed * self.wheel_radius) / v, 0.0), 1.0)

    @property
    def slip_front(self) -> float:
        return self.slip(self.wheel_speed_front)

    @property
    def slip_rear(self) -> float:
        return self.slip(self.wheel_speed_rear)


class BrakeSystem:
    """Decides front and rear brake torque commands each control step."""

    name: str = "brake system"

    def reset(self) -> None:  # pragma: no cover - default does nothing
        pass

    def command(self, m: AxleMeasurement, dt: float) -> tuple[float, float]:
        raise NotImplementedError


BalanceFn = Callable[[float], float]


@dataclass
class PerAxleABS(BrakeSystem):
    """Road-car style: driver demand split by a fixed balance, ABS on each axle.

    Any phase 1 ``BrakeController`` can be used per axle.
    """

    front: BrakeController
    rear: BrakeController
    driver_demand: float
    # Road cars sit slightly in front of the ideal balance so the rear never locks
    # first, which would make the car spin.
    balance: float = 0.78
    name: str = "per-axle ABS"

    def reset(self) -> None:
        self.front.reset()
        self.rear.reset()

    def command(self, m: AxleMeasurement, dt: float) -> tuple[float, float]:
        mf = Measurement(
            m.time, m.speed, m.wheel_speed_front, m.wheel_radius, self.balance * self.driver_demand
        )
        mr = Measurement(
            m.time,
            m.speed,
            m.wheel_speed_rear,
            m.wheel_radius,
            (1 - self.balance) * self.driver_demand,
        )
        return self.front.command(mf, dt), self.rear.command(mr, dt)


@dataclass
class ThresholdBrakingDriver(BrakeSystem):
    """A skilled driver braking at the limit in a car without ABS (as in F1).

    The driver modulates one pedal so that whichever axle is closest to locking sits
    at ``target_slip``. Pedal torque is split by the brake balance, which can be a
    constant or a function of speed (brake migration). With the wrong balance one
    axle hits the limit early and the other has grip left unused, so the car stops
    later. If the rear is the limiting axle the car is also prone to spinning.
    """

    balance: float | BalanceFn
    target_slip: float
    max_pedal_torque: float
    kp: float = 60_000.0
    ki: float = 1_500_000.0
    pedal_rate: float = 150_000.0  # N*m/s, how fast the driver can press
    name: str = "threshold-braking driver"
    _integral: float = field(default=0.0, init=False, repr=False)
    _pedal: float = field(default=0.0, init=False, repr=False)

    def reset(self) -> None:
        self._integral = 0.0
        self._pedal = 0.0

    def balance_at(self, speed: float) -> float:
        return self.balance(speed) if callable(self.balance) else self.balance

    def command(self, m: AxleMeasurement, dt: float) -> tuple[float, float]:
        error = self.target_slip - max(m.slip_front, m.slip_rear)
        raw = self.kp * error + self._integral
        if not ((raw >= self.max_pedal_torque and error > 0) or (raw <= 0 and error < 0)):
            self._integral += self.ki * error * dt
        target = min(max(raw, 0.0), self.max_pedal_torque)
        step = self.pedal_rate * dt
        self._pedal += max(-step, min(step, target - self._pedal))
        b = self.balance_at(m.speed)
        return b * self._pedal, (1 - b) * self._pedal


# ---------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------


@dataclass
class TwoAxleResult:
    system: str
    surface: str
    initial_speed: float
    final_speed: float
    t: np.ndarray
    v: np.ndarray
    decel: np.ndarray
    slip_front: np.ndarray
    slip_rear: np.ndarray
    load_front: np.ndarray
    load_rear: np.ndarray
    torque_front: np.ndarray
    torque_rear: np.ndarray
    temp_front: np.ndarray
    temp_rear: np.ndarray
    distance: float
    duration: float
    final_temps: tuple[float, float]
    energy_front: float  # J dissipated by front brakes
    energy_rear: float

    @property
    def peak_decel_g(self) -> float:
        return float(self.decel.max() / GRAVITY)

    @property
    def rear_limited_fraction(self) -> float:
        """Share of the stop where the rear axle is closer to locking than the front."""
        moving = self.v > 3.0
        if not moving.any():
            return 0.0
        return float(np.mean(self.slip_rear[moving] > self.slip_front[moving] + 1e-3))

    @property
    def locked_fraction(self) -> float:
        moving = self.v > 3.0
        if not moving.any():
            return 0.0
        locked = (self.slip_front[moving] > 0.9) | (self.slip_rear[moving] > 0.9)
        return float(np.mean(locked))


def simulate_two_axle(
    car: TwoAxleCar,
    tyre: MagicFormulaTyre,
    system: BrakeSystem,
    initial_speed: float,
    final_speed: float = 1.0,
    initial_temps: tuple[float, float] | None = None,
    plant_dt: float = 1e-4,
    control_dt: float = 1e-3,
    max_time: float = 60.0,
) -> TwoAxleResult:
    """Brake from ``initial_speed`` to ``final_speed`` (m/s) and log everything."""
    system.reset()
    substeps = max(1, round(control_dt / plant_dt))
    dt = control_dt / substeps
    r = car.wheel_radius
    thf, thr = car.thermal_front, car.thermal_rear

    v = initial_speed
    wf = wr = v / r
    tq_f = tq_r = 0.0
    temp_f, temp_r = initial_temps or (thf.ambient, thr.ambient)
    decel = 0.0
    x = t = 0.0
    e_f = e_r = 0.0
    keys = (
        "t",
        "v",
        "decel",
        "slip_front",
        "slip_rear",
        "load_front",
        "load_rear",
        "torque_front",
        "torque_rear",
        "temp_front",
        "temp_rear",
    )
    log: dict[str, list[float]] = {k: [] for k in keys}

    while v > final_speed and t < max_time:
        m = AxleMeasurement(t, v, wf, wr, r)
        cmd_f, cmd_r = system.command(m, control_dt)

        for _ in range(substeps):
            cap_f = car.max_brake_torque_front * thf.relative_friction(temp_f)
            cap_r = car.max_brake_torque_rear * thr.relative_friction(temp_r)
            fz_f, fz_r = car.axle_loads(v, decel)
            vv = max(v, 0.1)
            s_f = min(max((v - wf * r) / vv, 0.0), 1.0)
            s_r = min(max((v - wr * r) / vv, 0.0), 1.0)
            fx_f = tyre.friction(s_f) * fz_f
            fx_r = tyre.friction(s_r) * fz_r

            tq_f = _actuate(tq_f, min(max(cmd_f, 0.0), cap_f), car, dt)
            tq_r = _actuate(tq_r, min(max(cmd_r, 0.0), cap_r), car, dt)

            p_f, p_r = tq_f * wf, tq_r * wr
            temp_f += thf.derivative(temp_f, p_f, v) * dt
            temp_r += thr.derivative(temp_r, p_r, v) * dt
            e_f += p_f * dt
            e_r += p_r * dt

            decel = (fx_f + fx_r + car.drag(v)) / car.mass
            x += v * dt
            v = max(0.0, v - decel * dt)
            wf = min(max(0.0, wf + (fx_f * r - tq_f) / car.axle_inertia * dt), v / r)
            wr = min(max(0.0, wr + (fx_r * r - tq_r) / car.axle_inertia * dt), v / r)
            t += dt

        for k, val in zip(
            keys,
            (t, v, decel, s_f, s_r, fz_f, fz_r, tq_f, tq_r, temp_f, temp_r),
            strict=True,
        ):
            log[k].append(val)

    # Final bit to standstill (only when braking to rest).
    if final_speed <= 1.0 and v > 0 and decel > 0:
        x += v * v / (2 * decel)
        t += v / decel

    arrays = {k: np.asarray(vals) for k, vals in log.items()}
    return TwoAxleResult(
        system=system.name,
        surface=tyre.name,
        initial_speed=initial_speed,
        final_speed=final_speed,
        distance=x,
        duration=t,
        final_temps=(temp_f, temp_r),
        energy_front=e_f,
        energy_rear=e_r,
        **arrays,
    )


def _actuate(torque: float, command: float, car: TwoAxleCar, dt: float) -> float:
    rate = (command - torque) / car.actuator_tau
    rate = max(-car.actuator_rate_limit, min(car.actuator_rate_limit, rate))
    return max(0.0, torque + rate * dt)
