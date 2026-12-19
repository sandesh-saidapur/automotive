"""Powertrain components: engine, electric motor, gearbox, drive shaft, differential.

Phase 3 of BrakeLab. These are plain parameter objects with the small amount of
physics each part owns. The simulation that connects them is in ``drivetrain.py``.

All numbers in the presets are representative of the vehicle class, not any
manufacturer's data.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

RPM = 2 * math.pi / 60  # rad/s per rpm


def _interp(x: float, table: tuple[tuple[float, float], ...]) -> float:
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:], strict=False):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


@dataclass(frozen=True)
class Engine:
    """Combustion engine with a full-throttle torque curve.

    Attributes:
        name: Label.
        torque_curve: ``(rpm, N*m)`` points at full throttle.
        rev_limit: Hard limit, rpm. Torque is cut above it.
        inertia: Crankshaft, flywheel and clutch inertia, kg*m^2.
        drag_torque: Friction and pumping torque when closed throttle, N*m
            (gives engine braking).
    """

    name: str
    torque_curve: tuple[tuple[float, float], ...]
    rev_limit: float
    inertia: float
    drag_torque: float

    def torque(self, omega: float, throttle: float = 1.0) -> float:
        """Crank torque in N*m at engine speed ``omega`` (rad/s)."""
        rpm = omega / RPM
        if rpm >= self.rev_limit:
            return -self.drag_torque
        full = _interp(rpm, self.torque_curve)
        return throttle * full - (1.0 - throttle) * self.drag_torque

    def power(self, omega: float) -> float:
        return self.torque(omega) * omega

    def peak_power_rpm(self) -> float:
        rpms = range(int(self.torque_curve[0][0]), int(self.rev_limit), 50)
        return max(rpms, key=lambda r: self.power(r * RPM))


@dataclass(frozen=True)
class Motor:
    """Electric motor on the crankshaft (like an F1 MGU-K, or a hybrid road car).

    Delivers ``min(max_torque, max_power / omega)``. Energy store limits come in
    phase 5.
    """

    name: str
    max_torque: float
    max_power: float

    def torque(self, omega: float, demand: float = 1.0) -> float:
        if self.max_power <= 0:
            return 0.0
        return demand * min(self.max_torque, self.max_power / max(omega, 1.0))


NO_MOTOR = Motor("none", 0.0, 0.0)


@dataclass(frozen=True)
class Gearbox:
    """Stepped gearbox with a final drive.

    Attributes:
        ratios: Gear ratios, first gear first.
        final_drive: Final drive (differential) ratio.
        efficiency: Mechanical efficiency of gearbox plus final drive.
        output_inertia: Inertia on the output side (shafts, gears, diff), kg*m^2.
        shift_time: Torque-interruption time of one shift, s. A conventional
            manual or automated shift opens the clutch for this long; a seamless
            (zero-shift) gearbox has nearly zero.
    """

    ratios: tuple[float, ...]
    final_drive: float
    efficiency: float
    output_inertia: float
    shift_time: float

    def total_ratio(self, gear: int) -> float:
        """Overall ratio from crank to wheel for ``gear`` (1-based)."""
        return self.ratios[gear - 1] * self.final_drive

    @property
    def top_gear(self) -> int:
        return len(self.ratios)


@dataclass(frozen=True)
class DriveShaft:
    """Torsional spring and damper between the gearbox output and the wheels.

    Torque ``T = k * twist + c * (twist rate)``. Real shafts wind up like springs, and
    after every shift or wheel-spin event they ring at their natural frequency.
    """

    stiffness: float  # N*m/rad, both shafts together
    damping: float  # N*m*s/rad


@dataclass(frozen=True)
class Differential:
    """Rear differential: open, locked, or limited-slip.

    The diff splits input torque equally, then a locking torque moves torque from
    the faster wheel to the slower one. Locking torque is capped at
    ``preload + bias * |input torque|`` (a clutch-pack LSD with ramps).

    * Open: cap 0. Both wheels get the same torque, so the wheel with less grip
      limits the total.
    * Locked: very large cap. Both wheels turn at the same speed.
    * LSD: something in between.
    """

    name: str
    preload: float  # N*m
    bias: float  # locking torque per N*m of input torque
    lock_rate: float = 3000.0  # N*m per rad/s of speed difference (internal stiffness)

    def locking_torque(self, input_torque: float, speed_diff: float) -> float:
        """Torque moved from the faster to the slower wheel, N*m.

        Positive ``speed_diff`` (left faster) gives positive return, to subtract
        from the left wheel.
        """
        cap = self.preload + self.bias * abs(input_torque)
        return max(-cap, min(cap, self.lock_rate * speed_diff))


OPEN_DIFF = Differential("open", preload=0.0, bias=0.0)
LSD = Differential("limited-slip", preload=50.0, bias=0.25)  # torque bias ratio 3:1
LOCKED_DIFF = Differential("locked", preload=1e9, bias=0.0)


# ---------------------------------------------------------------------------
# Presets
# ---------------------------------------------------------------------------

# A 2.0 litre turbo petrol: flat torque from 1800 rpm, about 185 kW.
ROAD_ENGINE = Engine(
    name="2.0 turbo",
    torque_curve=((800, 180), (1800, 350), (4500, 350), (5500, 320), (6500, 270)),
    rev_limit=6800,
    inertia=0.20,
    drag_torque=40.0,
)
ROAD_GEARBOX = Gearbox(
    ratios=(4.71, 3.14, 2.11, 1.67, 1.29, 1.00, 0.84, 0.67),
    final_drive=3.15,
    efficiency=0.92,
    output_inertia=0.15,
    shift_time=0.25,
)
ROAD_SHAFT = DriveShaft(stiffness=12_000.0, damping=40.0)

# A 1.6 litre V6 turbo hybrid in the spirit of 2026 F1: roughly 400 kW from the
# combustion engine, 350 kW from the MGU-K, 15,000 rpm limit, 8 gears.
RACE_ENGINE = Engine(
    name="1.6 V6 turbo",
    torque_curve=(
        (4000, 200),
        (7000, 320),
        (9000, 360),
        (10500, 370),
        (12000, 345),
        (13500, 300),
        (15000, 250),
    ),
    rev_limit=15000,
    inertia=0.06,
    drag_torque=60.0,
)
RACE_MGUK = Motor("MGU-K (350 kW)", max_torque=500.0, max_power=350_000.0)
RACE_GEARBOX = Gearbox(
    ratios=(3.64, 3.04, 2.54, 2.13, 1.78, 1.49, 1.24, 1.04),
    final_drive=5.60,
    efficiency=0.95,
    output_inertia=0.05,
    shift_time=0.0,  # seamless shift
)
RACE_SHAFT = DriveShaft(stiffness=30_000.0, damping=60.0)
