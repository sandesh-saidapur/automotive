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
