"""Standard comparison: every controller on every surface."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from brakelab.controllers import BrakeController, NoABS, PISlipController, RuleBasedABS
from brakelab.simulation import SimConfig, SimResult, ideal_stopping_distance, kmh, simulate
from brakelab.tyre import SURFACES, MagicFormulaTyre
from brakelab.vehicle import ROAD_CAR, QuarterCar

ControllerFactory = Callable[[QuarterCar, MagicFormulaTyre], BrakeController]


def _no_abs(car: QuarterCar, tyre: MagicFormulaTyre) -> BrakeController:
    return NoABS()


def _rule_based(car: QuarterCar, tyre: MagicFormulaTyre) -> BrakeController:
    return RuleBasedABS()


def _pi_fixed(car: QuarterCar, tyre: MagicFormulaTyre) -> BrakeController:
    # Does not know the surface: one slip target and a cautious feed-forward.
    return PISlipController(
        target_slip=0.12,
        feedforward_torque=0.3 * car.normal_load * car.wheel_radius,
    )


def _pi_oracle(car: QuarterCar, tyre: MagicFormulaTyre) -> BrakeController:
    # Knows the true friction peak: the upper bound a surface estimator could reach.
    slip, mu = tyre.peak()
    return PISlipController(
        target_slip=slip,
        feedforward_torque=0.8 * mu * car.normal_load * car.wheel_radius,
        name="PI slip control, known surface",
    )


CONTROLLERS: dict[str, ControllerFactory] = {
    "none": _no_abs,
    "rule": _rule_based,
    "pi": _pi_fixed,
    "pi_oracle": _pi_oracle,
}


@dataclass
class ComparisonRow:
    surface: str
    controller: str
    stopping_distance: float
    ideal_distance: float
    mean_deceleration: float
    locked_fraction: float

    @property
    def vs_ideal(self) -> float:
        return self.stopping_distance / self.ideal_distance - 1.0


def run_comparison(
    initial_speed_kmh: float = 100.0,
    car: QuarterCar = ROAD_CAR,
    surfaces: dict[str, MagicFormulaTyre] | None = None,
    controllers: dict[str, ControllerFactory] | None = None,
    config: SimConfig | None = None,
) -> tuple[list[ComparisonRow], dict[tuple[str, str], SimResult]]:
    """Run each controller on each surface and return summary rows and full traces."""
    surfaces = surfaces or SURFACES
    controllers = controllers or CONTROLLERS
    v0 = kmh(initial_speed_kmh)
    rows: list[ComparisonRow] = []
    traces: dict[tuple[str, str], SimResult] = {}
    for s_key, tyre in surfaces.items():
        _, peak_mu = tyre.peak()
        for c_key, factory in controllers.items():
            result = simulate(car, tyre, factory(car, tyre), v0, config=config)
            traces[(s_key, c_key)] = result
            rows.append(
                ComparisonRow(
                    surface=tyre.name,
                    controller=result.controller,
                    stopping_distance=result.stopping_distance,
                    ideal_distance=ideal_stopping_distance(v0, peak_mu, car),
                    mean_deceleration=result.mean_deceleration,
                    locked_fraction=result.locked_fraction,
                )
            )
    return rows, traces


def rows_to_markdown(rows: list[ComparisonRow]) -> str:
    header = (
        "| Surface | Controller | Stopping distance (m) | vs. ideal | Mean decel (g) "
        "| Time wheel locked |\n| --- | --- | ---: | ---: | ---: | ---: |"
    )
    lines = [header]
    for r in rows:
        lines.append(
            f"| {r.surface} | {r.controller} | {r.stopping_distance:.1f} | "
            f"{r.vs_ideal:+.0%} | {r.mean_deceleration:.2f} | {r.locked_fraction:.0%} |"
        )
    return "\n".join(lines)
