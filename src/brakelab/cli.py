"""Command line entry point: ``brakelab compare | balance | thermal``."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from brakelab.plotting import (
    plot_axle_loads,
    plot_balance_sweep,
    plot_distance_bars,
    plot_stop,
    plot_temperature_run,
    plot_tyre_curves,
)
from brakelab.scenarios import rows_to_markdown, run_comparison
from brakelab.scenarios2 import balance_sweep, race_stint, repeated_road_stops
from brakelab.simulation import kmh
from brakelab.two_axle import RACE_CAR_2AXLE, ROAD_CAR_2AXLE, ideal_brake_balance
from brakelab.tyre import DRY_ASPHALT, RACE_SLICK, WET_ASPHALT
from brakelab.vehicle import RACE_CAR, ROAD_CAR

CARS = {"road": ROAD_CAR, "race": RACE_CAR}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="brakelab", description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    cmp = sub.add_parser("compare", help="Every controller on every surface.")
    cmp.add_argument("--speed", type=float, default=100.0, help="Initial speed, km/h.")
    cmp.add_argument("--car", choices=CARS, default="road")
    cmp.add_argument("--out", type=Path, default=Path("docs/figures"))

    bal = sub.add_parser("balance", help="Race car: braking distance against brake balance.")
    bal.add_argument("--out", type=Path, default=Path("docs/figures"))

    th = sub.add_parser("thermal", help="Brake temperature: race stint and road-car fade.")
    th.add_argument("--laps", type=int, default=3)
    th.add_argument("--out", type=Path, default=Path("docs/figures"))
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)

    if args.cmd == "compare":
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
    elif args.cmd == "balance":
        _balance(args.out)
    elif args.cmd == "thermal":
        _thermal(args.out, args.laps)
    print(f"\nFigures written to {args.out}/")


def _balance(out: Path) -> None:
    car, tyre = RACE_CAR_2AXLE, RACE_SLICK
    points, migration = balance_sweep(car, tyre)
    ideal = ideal_brake_balance(car, tyre, kmh(300))
    best = min(points, key=lambda p: p.distance)
    print("| Front balance | Distance 300-80 km/h (m) | Peak decel (g) | Rear-limited |")
    print("| ---: | ---: | ---: | ---: |")
    for p in points:
        print(
            f"| {p.balance:.0%} | {p.distance:.1f} | {p.peak_decel_g:.2f} | {p.rear_limited:.0%} |"
        )
    print(
        f"\nIdeal balance at 300 km/h: {ideal:.1%}. Best fixed: {best.balance:.0%} "
        f"({best.distance:.1f} m). Ideal at every speed: {migration.distance:.1f} m."
    )
    plot_balance_sweep(
        points,
        migration,
        ideal,
        out / "balance_sweep.png",
        "Race car, 300 to 80 km/h: braking distance against brake balance",
    )
    speeds = np.linspace(60, 330, 50)
    curves = {
        "race car, slicks": (speeds, [ideal_brake_balance(car, tyre, kmh(v)) for v in speeds]),
        "road car, dry": (
            speeds,
            [ideal_brake_balance(ROAD_CAR_2AXLE, DRY_ASPHALT, kmh(v)) for v in speeds],
        ),
        "road car, wet": (
            speeds,
            [ideal_brake_balance(ROAD_CAR_2AXLE, WET_ASPHALT, kmh(v)) for v in speeds],
        ),
    }
    plot_axle_loads(migration, curves, out / "axle_loads.png")


def _thermal(out: Path, laps: int) -> None:
    zones = race_stint(laps)
    print("| Lap | Zone | Entry-exit (km/h) | Distance (m) | Peak front disc (C) |")
    print("| ---: | ---: | --- | ---: | ---: |")
    for z in zones:
        print(
            f"| {z.lap + 1} | {z.zone + 1} | {z.v_in_kmh:.0f}-{z.v_out_kmh:.0f} | "
            f"{z.distance:.1f} | {z.peak_temp_front:.0f} |"
        )
    plot_temperature_run(
        zones,
        (400, 900),
        out / "race_brake_temps.png",
        f"Race car, {laps} laps from cold carbon brakes",
    )
    stops = repeated_road_stops()
    print("\n| Stop | Distance 160-40 km/h (m) | Peak front disc (C) |")
    print("| ---: | ---: | ---: |")
    for z in stops:
        print(f"| {z.lap + 1} | {z.distance:.1f} | {z.peak_temp_front:.0f} |")
    plot_temperature_run(
        stops,
        (100, 400),
        out / "road_brake_fade.png",
        "Road car, hard stops from 160 to 40 km/h every 15 s: brake fade",
    )


if __name__ == "__main__":
    main()
