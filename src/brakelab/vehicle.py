"""Quarter-car braking model.

One wheel carrying a quarter of the vehicle mass. Three states:

* ``v``      vehicle speed, m/s
* ``omega``  wheel angular speed, rad/s
* ``torque`` brake torque actually applied at the wheel, N*m

Equations of motion (braking, all quantities >= 0):

    m * dv/dt     = -Fx - F_drag
    J * domega/dt =  Fx * R - T_brake
    dT/dt         = (T_cmd - T) / tau          (brake actuator lag)

where ``Fx = mu(slip) * Fz`` comes from the tyre model. The actuator lag stands in
for hydraulic or brake-by-wire dynamics, and its rate limit stops the brake torque
from jumping instantly, which matters a lot for how well ABS can work.
"""

from __future__ import annotations

from dataclasses import dataclass

GRAVITY = 9.81  # m/s^2
AIR_DENSITY = 1.225  # kg/m^3


@dataclass(frozen=True)
class QuarterCar:
    """Parameters of a quarter-car braking model.

    Attributes:
        mass: Quarter of the vehicle mass, kg.
        wheel_radius: Rolling radius, m.
        wheel_inertia: Rotating inertia of wheel, hub and brake disc, kg*m^2.
        max_brake_torque: Largest torque the brake can produce, N*m.
        actuator_tau: First-order time constant of the brake actuator, s.
        actuator_rate_limit: Largest change of brake torque per second, N*m/s.
        drag_area: Quarter share of drag coefficient times frontal area, m^2.
    """

    mass: float = 400.0
    wheel_radius: float = 0.31
    wheel_inertia: float = 1.2
    max_brake_torque: float = 2500.0
    actuator_tau: float = 0.01
    actuator_rate_limit: float = 40_000.0
    drag_area: float = 0.18

    @property
    def normal_load(self) -> float:
        """Static wheel load Fz in N (no load transfer in the quarter-car model)."""
        return self.mass * GRAVITY

    def drag_force(self, v: float) -> float:
        """Aerodynamic drag share for this corner, N."""
        return 0.5 * AIR_DENSITY * self.drag_area * v * v


# A road car: about 1600 kg in total.
ROAD_CAR = QuarterCar()

# An open-wheel race car corner: light, with a stiff, fast brake system and lots of
# drag. Downforce is not modelled yet (it arrives with load transfer in phase 2).
RACE_CAR = QuarterCar(
    mass=200.0,
    wheel_radius=0.36,
    wheel_inertia=0.9,
    max_brake_torque=3000.0,
    actuator_tau=0.005,
    actuator_rate_limit=80_000.0,
    drag_area=0.35,
)
