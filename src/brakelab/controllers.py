"""Brake controllers.

Every controller turns a measurement into a brake torque command, once per
control period (1 ms by default, a typical brake ECU rate). The simulation holds
the command constant between control steps, the way a real ECU would.

Controllers see the wheel speed and a vehicle speed reference. In a real car the
vehicle speed must be estimated from the wheel speeds and an accelerometer; here
it is given directly, and noise can be added in the simulation to test robustness.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol


@dataclass(frozen=True)
class Measurement:
    """What the controller knows at one control step."""

    time: float
    vehicle_speed: float
    wheel_speed: float  # rad/s
    wheel_radius: float
    driver_demand: float  # brake torque the driver asks for, N*m

    @property
    def slip(self) -> float:
        v = max(self.vehicle_speed, 0.1)
        return min(max((v - self.wheel_speed * self.wheel_radius) / v, 0.0), 1.0)


class BrakeController(Protocol):
    name: str

    def reset(self) -> None: ...

    def command(self, m: Measurement, dt: float) -> float:
        """Return the brake torque command in N*m."""
        ...


@dataclass
class NoABS:
    """Passes the driver demand straight through. The wheel locks on hard stops."""

    name: str = "No ABS"

    def reset(self) -> None:
        pass

    def command(self, m: Measurement, dt: float) -> float:
        return m.driver_demand


@dataclass
class RuleBasedABS:
    """Classic threshold ABS: release, fast re-apply, then slow probing.

    Inspired by early production ABS logic:

    1. **Release.** When slip passes ``release_slip`` the controller remembers the
       torque at that moment (the "lock torque") and dumps torque quickly.
    2. **Hold.** As soon as the wheel starts spinning back up (its circumferential
       acceleration rises above ``hold_accel``), torque is held. Without this the
       controller would keep dumping torque long after the wheel has recovered.
    3. **Fast re-apply.** Once slip falls back below ``reapply_slip``, torque jumps
       quickly back to ``reapply_fraction`` of the lock torque.
    4. **Probe.** From there torque ramps up slowly until the wheel starts to lock
       again, and the cycle repeats.
    """

    release_slip: float = 0.20
    reapply_slip: float = 0.06
    reapply_fraction: float = 0.9
    release_rate: float = 40_000.0  # N*m/s
    fast_apply_rate: float = 40_000.0  # N*m/s
    probe_rate: float = 6_000.0  # N*m/s
    hold_accel: float = 0.0  # m/s^2, wheel circumferential acceleration
    min_speed: float = 2.0  # m/s; below this ABS hands back to the driver
    name: str = "Rule-based ABS"
    _torque: float = field(default=0.0, init=False, repr=False)
    _lock_torque: float | None = field(default=None, init=False, repr=False)
    _phase: str = field(default="apply", init=False, repr=False)
    _last_wheel_v: float | None = field(default=None, init=False, repr=False)

    def reset(self) -> None:
        self._torque = 0.0
        self._lock_torque = None
        self._phase = "apply"
        self._last_wheel_v = None

    def command(self, m: Measurement, dt: float) -> float:
        if m.vehicle_speed < self.min_speed:
            self._torque = m.driver_demand
            return self._torque

        slip = m.slip
        wheel_v = m.wheel_speed * m.wheel_radius
        wheel_accel = 0.0 if self._last_wheel_v is None else (wheel_v - self._last_wheel_v) / dt
        self._last_wheel_v = wheel_v

        if self._phase not in ("release", "hold") and slip > self.release_slip:
            self._phase = "release"
            self._lock_torque = self._torque
        elif self._phase == "release" and wheel_accel > self.hold_accel:
            self._phase = "hold"
        if self._phase in ("release", "hold") and slip < self.reapply_slip:
            self._phase = "reapply"

        if self._phase == "release":
            self._torque -= self.release_rate * dt
        elif self._phase == "hold":
            pass
        elif self._phase == "reapply":
            target = self.reapply_fraction * (self._lock_torque or m.driver_demand)
            self._torque = min(self._torque + self.fast_apply_rate * dt, target)
            if self._torque >= target:
                self._phase = "probe"
        elif self._phase == "probe":
            self._torque += self.probe_rate * dt
        else:  # initial apply: follow the driver as fast as allowed
            self._torque += self.fast_apply_rate * dt
        self._torque = min(max(self._torque, 0.0), m.driver_demand)
        return self._torque


@dataclass
class PISlipController:
    """Continuous slip controller: PI on slip error plus a feed-forward term.

    Feed-forward estimates the torque that balances the tyre force at the target
    slip (``mu_ff * Fz * R``), so the PI part only corrects the error. Integral
    anti-windup clamps the integrator whenever the output saturates.
    """

    target_slip: float = 0.12
    kp: float = 20_000.0  # N*m per unit slip
    ki: float = 400_000.0  # N*m per unit slip per s
    feedforward_torque: float = 0.0  # N*m; set from vehicle and expected grip
    min_speed: float = 2.0
    name: str = "PI slip control"
    _integral: float = field(default=0.0, init=False, repr=False)

    def reset(self) -> None:
        self._integral = 0.0

    def command(self, m: Measurement, dt: float) -> float:
        if m.vehicle_speed < self.min_speed:
            return m.driver_demand

        error = self.target_slip - m.slip  # positive: wheel has room for more torque
        raw = self.feedforward_torque + self.kp * error + self._integral
        out = min(max(raw, 0.0), m.driver_demand)
        # Conditional integration (anti-windup): skip the integral update when the
        # output is saturated and the error would push it further into saturation.
        pushing_up = raw >= m.driver_demand and error > 0
        pushing_down = raw <= 0.0 and error < 0
        if not (pushing_up or pushing_down):
            self._integral += self.ki * error * dt
        return out
