"""Lumped brake disc temperature model with temperature-dependent friction.

Each axle's discs are treated as one thermal mass:

    m * c * dT/dt = q * P_brake - (h0 + h1 * v) * A * (T - T_ambient)

* ``P_brake = T_brake * omega`` is the power the brake turns into heat.
* ``q`` is the share of that heat going into the disc (the rest goes to the pads,
  caliper and air).
* Convective cooling grows with vehicle speed, because brake ducts push more air.

The pad-disc friction coefficient changes with temperature. That scales the most
torque the brake can produce: a cold carbon brake is weak, an overheated road brake
fades. ``friction_table`` gives that scale factor against temperature.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BrakeThermal:
    """Thermal and friction properties of one axle's brakes.

    Attributes:
        name: Label for plots.
        disc_mass: Mass of all discs on the axle, kg.
        specific_heat: Disc specific heat, J/(kg*K).
        heat_partition: Share of brake power that heats the disc, 0..1.
        cooling_area: Disc area exposed to cooling air, m^2.
        h_static: Convective coefficient at standstill, W/(m^2*K).
        h_per_speed: Increase of the convective coefficient per m/s, W/(m^2*K*s/m).
        ambient: Ambient temperature, deg C.
        friction_table: ``(temperature_C, relative_friction)`` points, linearly
            interpolated and held flat outside the table.
    """

    name: str
    disc_mass: float
    specific_heat: float
    heat_partition: float
    cooling_area: float
    h_static: float
    h_per_speed: float
    ambient: float
    friction_table: tuple[tuple[float, float], ...]

    def relative_friction(self, temperature: float) -> float:
        """Scale factor on maximum brake torque at a disc temperature."""
        pts = self.friction_table
        if temperature <= pts[0][0]:
            return pts[0][1]
        for (t0, f0), (t1, f1) in zip(pts, pts[1:], strict=False):
            if temperature <= t1:
                return f0 + (f1 - f0) * (temperature - t0) / (t1 - t0)
        return pts[-1][1]

    def derivative(self, temperature: float, brake_power: float, speed: float) -> float:
        """dT/dt in K/s."""
        heat_in = self.heat_partition * brake_power
        h = self.h_static + self.h_per_speed * speed
        heat_out = h * self.cooling_area * (temperature - self.ambient)
        return (heat_in - heat_out) / (self.disc_mass * self.specific_heat)

    def cool(self, temperature: float, speed: float, duration: float, dt: float = 0.05) -> float:
        """Temperature after ``duration`` seconds of driving at ``speed`` without braking."""
        t = 0.0
        while t < duration:
            step = min(dt, duration - t)
            temperature += self.derivative(temperature, 0.0, speed) * step
            t += step
        return temperature


# Cast-iron discs with organic pads on a road car: fine up to about 400 deg C,
# fading beyond. Values are representative, not a specific product.
ROAD_IRON_FRONT = BrakeThermal(
    name="cast iron (front)",
    disc_mass=2 * 10.0,
    specific_heat=460.0,
    heat_partition=0.85,
    cooling_area=2 * 0.12,
    h_static=10.0,
    h_per_speed=4.0,
    ambient=20.0,
    friction_table=((0, 0.9), (100, 1.0), (400, 1.0), (550, 0.8), (700, 0.55)),
)
ROAD_IRON_REAR = BrakeThermal(
    name="cast iron (rear)",
    disc_mass=2 * 6.0,
    specific_heat=460.0,
    heat_partition=0.85,
    cooling_area=2 * 0.08,
    h_static=10.0,
    h_per_speed=3.0,
    ambient=20.0,
    friction_table=((0, 0.9), (100, 1.0), (400, 1.0), (550, 0.8), (700, 0.55)),
)

# Carbon-carbon discs on an open-wheel race car: weak when cold, best between about
# 400 and 900 deg C, and heavily ducted for cooling.
CARBON_FRONT = BrakeThermal(
    name="carbon-carbon (front)",
    disc_mass=2 * 1.2,
    specific_heat=1100.0,
    heat_partition=0.7,
    cooling_area=2 * 0.15,
    h_static=20.0,
    h_per_speed=4.0,
    ambient=30.0,
    friction_table=((0, 0.55), (200, 0.7), (400, 1.0), (900, 1.0), (1100, 0.85), (1300, 0.6)),
)
CARBON_REAR = BrakeThermal(
    name="carbon-carbon (rear)",
    disc_mass=2 * 1.0,
    specific_heat=1100.0,
    heat_partition=0.7,
    cooling_area=2 * 0.12,
    h_static=20.0,
    h_per_speed=3.5,
    ambient=30.0,
    friction_table=((0, 0.55), (200, 0.7), (400, 1.0), (900, 1.0), (1100, 0.85), (1300, 0.6)),
)
