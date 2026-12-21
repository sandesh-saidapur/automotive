"""Rear brake-by-wire and energy recovery (phase 5).

On a hybrid race car the rear axle is slowed by three things at once:

* the **friction brake** (carbon discs and calipers),
* **engine braking** from the gear the car is in (phase 4), which the driver can't
  control and which jumps at every downshift,
* **regeneration** by the MGU-K, limited by its torque, its power (350 kW in the 2026
  F1 rules) and by how much energy it may recover per lap (8.5 MJ in 2026).

The driver only sets the pedal and a front/rear **brake balance**. If the rear friction
brake ignored the other two, the rear axle would get more braking than the balance asks
for, and lock. A **brake-by-wire** (BBW) system measures or predicts engine braking and
regen and takes exactly that much off the rear friction brake, so the balance the
driver feels never changes.

This module does that blending in two ways:

* ``blend_lap``: quasi-static, sample by sample around a lap from the lap simulator.
  Compares a conventional hydraulic rear brake with brake-by-wire, and tracks the
  energy store limit.
* ``blend_transient``: one braking zone in the time domain with actuator dynamics. The
  caliper is slow (tens of ms), the electric machine is fast (a few ms), and engine
  braking steps at every downshift. It compares a BBW controller where the friction
  brake fills the gap with one where the fast regen trims the error the slow caliper
  leaves.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from brakelab.laptime import RACE_LAP_CAR, LapCar, LapResult, _normal_load
from brakelab.powertrain import RPM, Motor
from brakelab.thermal import BrakeThermal
from brakelab.vehicle import GRAVITY

# ---------------------------------------------------------------------------
# Regeneration limits
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class RecoveryRules:
    """Energy recovery limits.

    Attributes:
        name: Label.
        motor: The electric machine on the crankshaft (torque and power limits).
        harvest_limit: Electrical energy that may be recovered per lap, J.
        efficiency: Mechanical to electrical efficiency when regenerating.
    """

    name: str
    motor: Motor
    harvest_limit: float
    efficiency: float = 0.95


# 2026 F1 power unit rules: 350 kW MGU-K, up to 8.5 MJ recovered per lap.
RULES_2026 = RecoveryRules(
    "2026 rules: 350 kW, 8.5 MJ/lap", Motor("MGU-K", 500.0, 350_000.0), 8.5e6
)
# 2014 to 2025 rules: 120 kW MGU-K, 2 MJ recovered per lap.
RULES_2014 = RecoveryRules(
    "2014-25 rules: 120 kW, 2 MJ/lap", Motor("MGU-K", 200.0, 120_000.0), 2.0e6
)
NO_RECOVERY = RecoveryRules("no recovery", Motor("none", 0.0, 0.0), 0.0)


def regen_force_limit(lc: LapCar, rules: RecoveryRules, v: float, gear: int) -> float:
    """Largest regen braking force at the rear wheels, N (torque and power limits)."""
    m = rules.motor
    if m.max_power <= 0 or v < 1.0:
        return 0.0
    gb = lc.car.gearbox
    r = lc.car.body.wheel_radius
    omega_crank = v / r * gb.total_ratio(gear)
    torque = min(m.max_torque, m.max_power / max(omega_crank, 1.0))
    # Engine speed below ~4000 rpm: fade out so the machine isn't asked for torque at
    # standstill (and the gearbox isn't driven backwards through a launch).
    fade = min(1.0, omega_crank / (4000.0 * RPM))
    return torque * gb.total_ratio(gear) / r * fade


# ---------------------------------------------------------------------------
# Quasi-static blending around a lap
# ---------------------------------------------------------------------------


@dataclass
class LapBlend:
    """Rear-axle braking split around a lap, for one brake system and set of rules."""

    system: str
    rules: RecoveryRules
    balance: float  # front share the driver set
    time: np.ndarray
    braking: np.ndarray  # mask
    total: np.ndarray  # N, total tyre braking force needed
    rear_target: np.ndarray  # N, rear share the balance asks for
    friction_front: np.ndarray  # N
    friction_rear: np.ndarray  # N
    engine: np.ndarray  # N
    regen: np.ndarray  # N
    rear_capacity: np.ndarray  # N, rear tyre grip at that moment
    harvested: float  # J (electrical) recovered this lap
    v: np.ndarray

    @property
    def rear_actual(self) -> np.ndarray:
        return self.friction_rear + self.engine + self.regen

    @property
    def actual_balance(self) -> np.ndarray:
        """Front share of braking actually delivered (nan when not braking)."""
        tot = self.friction_front + self.rear_actual
        with np.errstate(invalid="ignore", divide="ignore"):
            return np.where(self.braking & (tot > 0), self.friction_front / tot, np.nan)

    @property
    def max_balance_shift(self) -> float:
        """Largest rearward shift of the balance while braking hard, percentage points."""
        hard = self.braking & (self.total > 0.3 * self.total.max())
        return float(np.nanmax(self.balance - self.actual_balance[hard]) * 100)

    @property
    def rear_overload(self) -> float:
        """Peak rear braking above the rear tyres' grip, as a share of that grip.

        Above zero the rear wheels would lock (or ABS-less, the car would spin)."""
        hard = self.braking & (self.rear_capacity > 0)
        return float(
            np.max((self.rear_actual[hard] - self.rear_capacity[hard]) / self.rear_capacity[hard])
        )

    def energy(self, force: np.ndarray) -> float:
        """Work done by one braking force over the lap, J."""
        dt = np.diff(self.time, append=self.time[-1] + (self.time[-1] - self.time[-2]))
        return float(np.sum(force * self.v * dt))

    @property
    def rear_energy_split(self) -> dict[str, float]:
        parts = {"friction": self.friction_rear, "engine": self.engine, "regen": self.regen}
        e = {k: self.energy(f) for k, f in parts.items()}
        total = sum(e.values())
        return {k: x / total for k, x in e.items()}


def _demand(res: LapResult, lc: LapCar):
    """Total tyre braking force and the rear tyres' grip, sample by sample."""
    body = lc.car.body
    g_sin = GRAVITY * res.track.grade / np.sqrt(1 + res.track.grade**2)
    drag = np.array([body.drag(v) for v in res.v])
    braking = res.ax < -0.5
    # m ax = -F_tyre - drag - m g sin(theta)
    total = np.where(braking, np.maximum(body.mass * (-res.ax - g_sin) - drag, 0.0), 0.0)
    vert = res.track.vertical_curvature
    cos_t = 1 / np.sqrt(1 + res.track.grade**2)
    cap = np.zeros_like(total)
    for i in np.flatnonzero(braking):
        v = res.v[i]
        _, fz_r = body.axle_loads(v, -res.ax[i])
        # Crests, dips and slopes scale the load (as in the lap simulator).
        flat = body.mass * GRAVITY + body.downforce(v)
        load = _normal_load(lc, v, float(vert[i]), float(cos_t[i]))
        cap[i] = lc.mu_at(load) * fz_r * load / flat
    return braking, total, cap


def blend_lap(
    res: LapResult,
    lc: LapCar = RACE_LAP_CAR,
    rules: RecoveryRules = RULES_2026,
    balance: float = 0.58,
    brake_by_wire: bool = True,
) -> LapBlend:
    """Split each braking sample of a lap into front friction, rear friction, engine and regen.

    The lap's deceleration trace is fixed (the driver brakes to the same marks), so the
    total tyre force is fixed too. What changes is who supplies the rear share.

    * Brake-by-wire: regen takes what it can of ``rear target - engine``, and the rear
      friction brake supplies the rest, so the balance stays exactly where it was set.
    * Conventional: the hydraulic system splits the pedal force at ``balance`` whatever
      else is happening. Engine braking and regen come on top at the rear, and the
      driver presses less to get the same deceleration, so the balance moves rearwards.

    Regen stops for the rest of the lap once ``rules.harvest_limit`` is reached.
    """
    braking, total, cap = _demand(res, lc)
    t = res.time
    dt = np.diff(t, append=t[-1] + (t[-1] - t[-2]))
    n = len(total)
    ff = np.zeros(n)
    fr = np.zeros(n)
    eng = np.zeros(n)
    reg = np.zeros(n)
    harvested = 0.0
    for i in np.flatnonzero(braking):
        v, gear = res.v[i], int(res.gear[i])
        rear_target = (1 - balance) * total[i]
        e = min(res.engine_brake[i], total[i])
        g_lim = regen_force_limit(lc, rules, v, gear)
        budget = rules.harvest_limit - harvested
        g_lim = 0.0 if budget <= 0 else min(g_lim, budget / (rules.efficiency * v * dt[i]))
        if brake_by_wire:
            e = min(e, rear_target)  # (if engine alone over-brakes the rear, BBW can't help)
            g = min(g_lim, rear_target - e)
            ff[i] = balance * total[i]
            fr[i] = rear_target - e - g
        else:
            g = min(g_lim, total[i] - e)
            pedal = total[i] - e - g
            ff[i] = balance * pedal
            fr[i] = (1 - balance) * pedal
        eng[i] = e
        reg[i] = g
        harvested += g * v * dt[i] * rules.efficiency
    return LapBlend(
        system="brake-by-wire" if brake_by_wire else "conventional",
        rules=rules,
        balance=balance,
        time=t,
        braking=braking,
        total=total,
        rear_target=(1 - balance) * total,
        friction_front=ff,
        friction_rear=fr,
        engine=eng,
        regen=reg,
        rear_capacity=cap,
        harvested=harvested,
        v=res.v,
    )


# ---------------------------------------------------------------------------
# Rear disc temperature over a stint
# ---------------------------------------------------------------------------


def disc_temperatures(
    blend: LapBlend, disc: BrakeThermal, laps: int = 5, start: float | None = None
) -> np.ndarray:
    """Rear disc temperature over ``laps`` laps of this blend (repeats the lap), deg C."""
    temp = disc.ambient + 150.0 if start is None else start
    t = blend.time
    dt = np.diff(t, append=t[-1] + (t[-1] - t[-2]))
    power = blend.friction_rear * blend.v
    out = np.empty(laps * len(t))
    k = 0
    for _ in range(laps):
        for i in range(len(t)):
            # Sub-step long samples so the explicit update stays stable.
            steps = max(1, math.ceil(dt[i] / 0.02))
            h = dt[i] / steps
            for _ in range(steps):
                temp += disc.derivative(temp, power[i], blend.v[i]) * h
            out[k] = temp
            k += 1
    return out


# ---------------------------------------------------------------------------
# One braking zone in the time domain
# ---------------------------------------------------------------------------


@dataclass
class Transient:
    controller: str
    t: np.ndarray
    rear_target: np.ndarray
    engine: np.ndarray
    regen: np.ndarray
    friction_rear: np.ndarray
    total: np.ndarray

    @property
    def rear_actual(self) -> np.ndarray:
        return self.engine + self.regen + self.friction_rear

    @property
    def active(self) -> np.ndarray:
        """Hard braking: total force above 30% of the zone's peak."""
        return self.total > 0.3 * self.total.max()

    @property
    def balance_error(self) -> np.ndarray:
        """Rearward shift of the brake balance from the target, percentage points.

        Positive means more rear braking than the driver set (the dangerous direction:
        rear locking). Zero outside hard braking."""
        with np.errstate(invalid="ignore", divide="ignore"):
            err = (self.rear_actual - self.rear_target) / self.total
        return np.where(self.active, err * 100, 0.0)

    @property
    def peak_rearward(self) -> float:
        return float(max(np.max(self.balance_error), 0.0))

    @property
    def peak_error(self) -> float:
        return float(np.max(np.abs(self.balance_error)))

    @property
    def rms_error(self) -> float:
        return float(np.sqrt(np.mean(self.balance_error[self.active] ** 2)))


def _first_order(cmd: np.ndarray, tau: float, dt: float) -> np.ndarray:
    out = np.empty_like(cmd)
    y = cmd[0]
    a = dt / (tau + dt)
    for i, c in enumerate(cmd):
        y += a * (c - y)
        out[i] = y
    return out


def blend_transient(
    res: LapResult,
    window: slice,
    lc: LapCar = RACE_LAP_CAR,
    rules: RecoveryRules = RULES_2026,
    balance: float = 0.58,
    caliper_tau: float = 0.030,
    motor_tau: float = 0.004,
    engine_tau: float = 0.010,
    regen_trims: bool = True,
    pedal_tau: float = 0.040,
    dt: float = 0.0005,
) -> Transient:
    """Simulate the rear axle through one braking zone with actuator dynamics.

    The lap result gives speed, gear and deceleration along the zone; it is resampled
    in time every ``dt``. Engine braking follows the gear with a short lag, so each
    downshift is a step. The BBW controller knows the rear target and an estimate of
    engine braking (from gear and speed). Two strategies:

    * ``regen_trims=False``: regen command = what it can do of ``target - engine``; the
      friction brake is commanded the rest. The slow caliper leaves an error at every
      step.
    * ``regen_trims=True``: the friction brake is commanded the same, but the regen
      command is ``target - engine - measured caliper force``, so the fast machine fills
      whatever the caliper hasn't delivered yet (within its limits).
    """
    t_lap = res.time[window]
    t = np.arange(t_lap[0], t_lap[-1], dt)
    v = np.interp(t, t_lap, res.v[window])
    gear = res.gear[window][np.searchsorted(t_lap, t, side="right") - 1]
    braking, total_lap, _ = _demand(res, lc)
    # The driver doesn't hit the pedal instantly: about 40 ms to build pressure.
    total = _first_order(np.interp(t, t_lap, total_lap[window]), pedal_tau, dt)
    target = (1 - balance) * total
    eng_static = np.array(
        [
            min(float(e), tr) if tr > 0 else 0.0
            for e, tr in zip(np.interp(t, t_lap, res.engine_brake[window]), target, strict=True)
        ]
    )
    # Engine braking lags a little behind each downshift (clutch, driveline compliance).
    engine = _first_order(eng_static, engine_tau, dt)
    g_lim = np.array(
        [regen_force_limit(lc, rules, vi, int(g)) for vi, g in zip(v, gear, strict=True)]
    )

    a_cal = dt / (caliper_tau + dt)
    a_mot = dt / (motor_tau + dt)
    fric = 0.0
    reg = 0.0
    fr_out = np.empty_like(t)
    rg_out = np.empty_like(t)
    for i in range(len(t)):
        # The controller estimates engine braking from gear and speed (no lag known).
        e_est = eng_static[i]
        reg_cmd_ff = min(g_lim[i], max(target[i] - e_est, 0.0))
        fric_cmd = max(target[i] - e_est - reg_cmd_ff, 0.0)
        fric += a_cal * (fric_cmd - fric)
        reg_cmd = min(g_lim[i], max(target[i] - e_est - fric, 0.0)) if regen_trims else reg_cmd_ff
        reg += a_mot * (reg_cmd - reg)
        fr_out[i] = fric
        rg_out[i] = reg
    return Transient(
        "regen trims the caliper" if regen_trims else "friction fills the gap",
        t - t[0],
        target,
        engine,
        rg_out,
        fr_out,
        total,
    )
