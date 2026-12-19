"""Longitudinal tyre model based on the Pacejka "Magic Formula".

The Magic Formula maps longitudinal slip to a friction coefficient:

    mu(slip) = D * sin(C * atan(B*slip - E*(B*slip - atan(B*slip))))

and the braking force is ``Fx = mu(slip) * Fz``.

Slip convention (braking): ``slip = (v - omega*R) / v``. A free-rolling wheel
has slip 0, a locked wheel has slip 1. Positive force decelerates the vehicle.

The surface coefficients below are the widely used textbook set for dry asphalt,
wet asphalt, snow and ice (see e.g. the MathWorks "Tire-Road Interaction (Magic
Formula)" block reference). They describe a generic passenger tyre, not a
specific product, which is good enough to show how ABS behaves on each surface.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class MagicFormulaTyre:
    """Pure-longitudinal Magic Formula tyre.

    Attributes:
        name: Human-readable surface name.
        b: Stiffness factor.
        c: Shape factor.
        d: Peak friction coefficient (peak factor divided by Fz).
        e: Curvature factor.
    """

    name: str
    b: float
    c: float
    d: float
    e: float

    def friction(self, slip: float) -> float:
        """Friction coefficient mu for a given longitudinal slip in [0, 1]."""
        bs = self.b * slip
        return self.d * math.sin(self.c * math.atan(bs - self.e * (bs - math.atan(bs))))

    def force(self, slip: float, normal_load: float) -> float:
        """Longitudinal braking force in N for a slip and normal load in N."""
        return self.friction(slip) * normal_load

    def peak(self, resolution: int = 10_000) -> tuple[float, float]:
        """Return ``(optimal_slip, peak_mu)`` by dense search over slip in (0, 1]."""
        best_slip, best_mu = 0.0, 0.0
        for i in range(1, resolution + 1):
            s = i / resolution
            mu = self.friction(s)
            if mu > best_mu:
                best_slip, best_mu = s, mu
        return best_slip, best_mu

    @property
    def locked_mu(self) -> float:
        """Friction coefficient of a fully locked (sliding) wheel."""
        return self.friction(1.0)


DRY_ASPHALT = MagicFormulaTyre("dry asphalt", b=10.0, c=1.9, d=1.0, e=0.97)
WET_ASPHALT = MagicFormulaTyre("wet asphalt", b=12.0, c=2.3, d=0.82, e=1.0)
SNOW = MagicFormulaTyre("snow", b=5.0, c=2.0, d=0.3, e=1.0)
ICE = MagicFormulaTyre("ice", b=4.0, c=2.0, d=0.1, e=1.0)

SURFACES: dict[str, MagicFormulaTyre] = {
    "dry": DRY_ASPHALT,
    "wet": WET_ASPHALT,
    "snow": SNOW,
    "ice": ICE,
}

# A generic racing slick at working temperature: much more grip than a road tyre and
# a slightly sharper peak. Representative only; real slick data is confidential.
RACE_SLICK = MagicFormulaTyre("race slick", b=12.0, c=1.9, d=1.7, e=0.97)


@dataclass(frozen=True)
class CombinedSlipTyre:
    """Tyre with longitudinal and lateral grip sharing one friction budget.

    Phase 2b. Braking and cornering compete for the same grip: a tyre that brakes at
    its limit has little left for turning, and a locked wheel cannot steer at all.
    This uses the normalised-slip method, a simple and widely used approximation:

    * ``sx = slip / slip_peak`` and ``sy = tan(alpha) / tan(alpha_peak)``
    * ``s = hypot(sx, sy)``; total friction is the longitudinal Magic Formula curve
      evaluated at ``s * slip_peak`` (so it peaks when ``s = 1``)
    * the force points along ``(sx, sy)``, which gives a friction circle

    **Load sensitivity.** Real tyres lose friction coefficient as load rises, so
    doubling the load gives less than double the grip. Peak friction is scaled by
    ``1 - load_sensitivity * (Fz / nominal_load - 1)``.

    Attributes:
        longitudinal: Magic Formula curve for pure braking.
        alpha_peak_deg: Slip angle of peak cornering force, degrees.
        load_sensitivity: Drop in friction per unit of extra relative load.
    """

    longitudinal: MagicFormulaTyre
    alpha_peak_deg: float = 7.0
    load_sensitivity: float = 0.0

    @property
    def name(self) -> str:
        return self.longitudinal.name

    @property
    def slip_peak(self) -> float:
        return self.longitudinal.peak()[0]

    def load_scale(self, normal_load: float, nominal_load: float) -> float:
        """Friction scale factor from load sensitivity (never below 0.3)."""
        if nominal_load <= 0:
            return 1.0
        return max(0.3, 1.0 - self.load_sensitivity * (normal_load / nominal_load - 1.0))

    def forces(
        self, slip: float, alpha: float, normal_load: float, nominal_load: float, slip_peak: float
    ) -> tuple[float, float]:
        """Return ``(braking_force, lateral_force)`` in N.

        Args:
            slip: Braking slip, 0 rolling to 1 locked.
            alpha: Slip angle in rad. Positive alpha gives positive lateral force.
            normal_load: Tyre (or axle) load, N.
            nominal_load: Load at which the Magic Formula coefficients apply, N.
            slip_peak: Peak braking slip (pass ``self.slip_peak``, cached by caller).
        """
        sx = slip / slip_peak
        sy = math.tan(alpha) / math.tan(math.radians(self.alpha_peak_deg))
        s = math.hypot(sx, sy)
        if s < 1e-9:
            return 0.0, 0.0
        mu = self.longitudinal.friction(s * slip_peak) * self.load_scale(normal_load, nominal_load)
        total = mu * normal_load
        return total * sx / s, total * sy / s


# Combined-slip versions of the surfaces. Road tyres peak around 7 degrees of slip
# angle, slicks earlier and sharper. Load sensitivity values are typical magnitudes.
ROAD_DRY_COMBINED = CombinedSlipTyre(DRY_ASPHALT, alpha_peak_deg=7.0, load_sensitivity=0.1)
ROAD_WET_COMBINED = CombinedSlipTyre(WET_ASPHALT, alpha_peak_deg=6.0, load_sensitivity=0.1)
RACE_SLICK_COMBINED = CombinedSlipTyre(RACE_SLICK, alpha_peak_deg=5.0, load_sensitivity=0.1)
