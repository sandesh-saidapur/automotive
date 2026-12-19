"""Command line entry point: ``brakelab compare``."""

from __future__ import annotations

import argparse
from pathlib import Path

from brakelab.plotting import plot_distance_bars, plot_stop, plot_tyre_curves
from brakelab.scenarios import rows_to_markdown, run_comparison
from brakelab.vehicle import RACE_CAR, ROAD_CAR

CARS = {"road": ROAD_CAR, "race": RACE_CAR}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="brakelab", description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    cmp = sub.add_parser("compare", help="Every controller on every surface.")
    cmp.add_argument("--speed", type=float, default=100.0, help="Initial speed, km/h.")
    cmp.add_argument("--car", choices=CARS, default="road")
    cmp.add_argument("--out", type=Path, default=Path("docs/figures"))
    args = parser.parse_args(argv)

    if args.cmd == "compare":
        args.out.mkdir(parents=True, exist_ok=True)
        rows, traces = run_comparison(args.speed, car=CARS[args.car])
        print(rows_to_markdown(rows))
        plot_tyre_curves(args.out / "tyre_curves.png")
        plot_distance_bars(rows, args.out / "stopping_distance.png")
        for surface in ("dry", "wet", "ice"):
            results = [r for (s, _), r in traces.items() if s == surface]
            plot_stop(
                results,
                args.out / f"stop_{surface}.png",
                f"Emergency stop from {args.speed:.0f} km/h on {results[0].surface}",
            )
        print(f"\nFigures written to {args.out}/")


if __name__ == "__main__":
    main()
