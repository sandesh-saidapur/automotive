"""Command line entry point for every BrakeLab study (run ``brakelab --help``)."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from brakelab.plotting import (
    plot_acceleration,
    plot_axle_loads,
    plot_balance_migration,
    plot_balance_sweep,
    plot_braking_zone,
    plot_correlation,
    plot_distance_bars,
    plot_gearing,
    plot_lap_overview,
    plot_shift_shock,
    plot_shift_sweeps,
    plot_split_grip,
    plot_stability_map,
    plot_stop,
    plot_swerve,
    plot_temperature_run,
    plot_tyre_curves,
)
from brakelab.scenarios import rows_to_markdown, run_comparison
from brakelab.scenarios2 import balance_sweep, race_stint, repeated_road_stops
from brakelab.scenarios3 import brake_and_swerve, trail_braking_map
from brakelab.scenarios_drivetrain import (
    race_acceleration,
    shift_shock,
    shift_time_sweep,
    split_grip_launch,
    upshift_rpm_sweep,
)
from brakelab.scenarios_lap import (
    base_lap,
    braking_zone_window,
    downshift_sweep,
    gearing_study,
    rear_braking_split,
    shift_time_lap_cost,
)
from brakelab.simulation import kmh
from brakelab.two_axle import (
    RACE_CAR_2AXLE,
    ROAD_CAR_2AXLE,
    ideal_brake_balance,
    ideal_brake_balance_load_sensitive,
)
from brakelab.tyre import (
    DRY_ASPHALT,
    RACE_SLICK,
    RACE_SLICK_COMBINED,
    ROAD_DRY_COMBINED,
    WET_ASPHALT,
)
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

    co = sub.add_parser("corner", help="Braking while turning: swerve and trail braking.")
    co.add_argument("--out", type=Path, default=Path("docs/figures"))

    dr = sub.add_parser("drivetrain", help="Acceleration, shifts and differentials.")
    dr.add_argument("--out", type=Path, default=Path("docs/figures"))

    lp = sub.add_parser("lap", help="Lap simulation, gearing, shift time, engine braking.")
    lp.add_argument("--out", type=Path, default=Path("docs/figures"))

    bw = sub.add_parser("bbw", help="Brake-by-wire, regen limits, rear disc temperature.")
    bw.add_argument("--out", type=Path, default=Path("docs/figures"))
    hi = sub.add_parser("hil", help="C brake-by-wire controller in the loop over CAN.")
    hi.add_argument("--out", type=Path, default=Path("docs/figures"))
    gb = sub.add_parser("gearbox", help="Gear tooth counts, sizing and layout drawing.")
    gb.add_argument("--out", type=Path, default=Path("docs/figures"))
    db = sub.add_parser("dashboard", help="Export the data for the web dashboard.")
    db.add_argument("--out", type=Path, default=Path("docs/dashboard/data.json"))
    hl = sub.add_parser("health", help="Gearbox health monitoring on synthetic bench data.")
    hl.add_argument("--out", type=Path, default=Path("docs/figures"))
    bx = sub.add_parser("bathurst", help="Lap of Mount Panorama with elevation, two cars.")
    bx.add_argument("--out", type=Path, default=Path("docs/figures"))
    cr = sub.add_parser("correlate", help="Compare the lap sim with a real F1 lap (FastF1).")
    cr.add_argument("--year", type=int, default=2024)
    cr.add_argument("--event", default="Monza")
    cr.add_argument("--session", default="Q")
    cr.add_argument("--driver", default=None, help="Three-letter code, e.g. LEC.")
    cr.add_argument("--out", type=Path, default=Path("docs/figures"))
    args = parser.parse_args(argv)
    (args.out.parent if args.out.suffix else args.out).mkdir(parents=True, exist_ok=True)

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
    elif args.cmd == "corner":
        _corner(args.out)
    elif args.cmd == "drivetrain":
        _drivetrain(args.out)
    elif args.cmd == "lap":
        _lap(args.out)
    elif args.cmd == "bathurst":
        _bathurst(args.out)
    elif args.cmd == "bbw":
        _bbw(args.out)
    elif args.cmd == "health":
        _health(args.out)
    elif args.cmd == "hil":
        _hil(args.out)
    elif args.cmd == "gearbox":
        _gearbox(args.out)
    elif args.cmd == "dashboard":
        _dashboard(args.out)
    elif args.cmd == "correlate":
        _correlate(args)
    if args.cmd != "dashboard":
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


def _corner(out: Path) -> None:
    swerve = brake_and_swerve()
    print("| Brake system | Sideways at end (m) | Heading change (deg) | Peak body slip (deg) |")
    print("| --- | ---: | ---: | ---: |")
    for label, r in swerve.items():
        print(
            f"| {label} | {r.y[-1]:.1f} | {r.heading_change_deg:.0f} | {r.max_sideslip_deg:.1f} |"
        )
    plot_swerve(
        swerve,
        out / "swerve_paths.png",
        "Road car, wet road, 100 km/h: full brake, then steer at 0.3 s",
    )

    smap = trail_braking_map()
    print(f"\nTrail-braking map at {smap.speed_kmh:.0f} km/h, {smap.lateral_g:.2f} g corner.")
    print("Peak body slip angle (deg); rows: pedal share, columns: front balance")
    print("| Pedal | " + " | ".join(f"{b:.0%}" for b in smap.balances) + " |")
    print("| ---: |" + " ---: |" * len(smap.balances))
    for f, row in zip(smap.pedal_fractions, smap.max_sideslip, strict=True):
        print(f"| {f:.0%} | " + " | ".join(f"{x:.1f}" for x in row) + " |")
    plot_stability_map(smap, out / "trail_brake_map.png")

    speeds = np.linspace(60, 330, 50)
    curves = {
        "race car, constant tyre friction": (
            speeds,
            [ideal_brake_balance(RACE_CAR_2AXLE, RACE_SLICK, kmh(v)) for v in speeds],
        ),
        "race car, load-sensitive tyre": (
            speeds,
            [
                ideal_brake_balance_load_sensitive(RACE_CAR_2AXLE, RACE_SLICK_COMBINED, kmh(v))
                for v in speeds
            ],
        ),
        "road car, constant tyre friction": (
            speeds,
            [ideal_brake_balance(ROAD_CAR_2AXLE, DRY_ASPHALT, kmh(v)) for v in speeds],
        ),
        "road car, load-sensitive tyre": (
            speeds,
            [
                ideal_brake_balance_load_sensitive(ROAD_CAR_2AXLE, ROAD_DRY_COMBINED, kmh(v))
                for v in speeds
            ],
        ),
    }
    plot_balance_migration(curves, out / "balance_migration.png")
    race = curves["race car, load-sensitive tyre"][1]
    print(
        f"\nLoad-sensitive ideal race-car balance: {race[0]:.1%} at 60 km/h, "
        f"{race[-1]:.1%} at 330 km/h."
    )


def _drivetrain(out: Path) -> None:
    race = race_acceleration()
    print(
        f"Race car: 0-100 km/h {race.time_between(3.0, kmh(100)):.2f} s (rolling start), "
        f"100-200 km/h {race.time_between(kmh(100), kmh(200)):.2f} s, "
        f"100-300 km/h {race.time_between(kmh(100), kmh(300)):.2f} s"
    )
    plot_acceleration(
        race, out / "race_acceleration.png", "Race car, full throttle to 310 km/h, seamless shifts"
    )

    shock = shift_shock()
    for st, r in shock.items():
        t0 = r.shift_times[1]
        win = (r.t > t0) & (r.t < t0 + 1.0)
        print(
            f"Road car, shift time {st * 1000:.0f} ms: peak shaft torque after the 2-3 shift "
            f"{r.shaft_torque[win].max():.0f} N*m, 0-100 km/h "
            f"{r.time_between(3.0, kmh(100)):.2f} s"
        )
    plot_shift_shock(shock, out / "shift_shock.png")

    rpm_pts = upshift_rpm_sweep()
    print("\n| Upshift rpm | Time 100-300 km/h (s) |\n| ---: | ---: |")
    for p in rpm_pts:
        print(f"| {p.value:,.0f} | {p.time:.3f} |")
    sweeps = shift_time_sweep()
    print("\n| Shift time (ms) | " + " | ".join(sweeps) + " |")
    print("| ---: |" + " ---: |" * len(sweeps))
    for k in range(len(next(iter(sweeps.values())))):
        st = next(iter(sweeps.values()))[k].value
        print(
            f"| {st * 1000:.0f} | "
            + " | ".join(f"+{v[k].time:.2f} s" for v in sweeps.values())
            + " |"
        )
    plot_shift_sweeps(rpm_pts, sweeps, out / "shift_strategy.png")

    split = split_grip_launch()
    print("\n| Differential | Time 3-60 km/h (s) | Mean yaw moment (N*m) |\n| --- | ---: | ---: |")
    for name, r in split.items():
        print(f"| {name} | {r.t[-1]:.1f} | {r.mean_yaw_moment():.0f} |")
    plot_split_grip(split, out / "split_grip_launch.png")


def _gearbox(out: Path) -> None:
    from brakelab.gearbox_design import design_gearbox_layout, export_dxf
    from brakelab.plotting import plot_gearbox_layout
    from brakelab.powertrain import RACE_ENGINE, RACE_GEARBOX, RACE_MGUK

    d = design_gearbox_layout(RACE_GEARBOX, RACE_ENGINE, RACE_MGUK)
    print(
        f"Race gearbox at {d.input_torque:.0f} N*m input: module {d.module:g} mm, centre "
        f"distance {d.centre_distance:.0f} mm, cluster {d.cluster_length:.0f} mm long, gears "
        f"{d.gear_mass:.1f} kg, worst ratio error {100 * d.max_ratio_error:.2f}%; final drive "
        f"{d.drop.z_driver}:{d.drop.z_driven} drop and {d.bevel_pinion}:{d.bevel_crown} bevel "
        f"= {d.final_ratio:.3f} (target {d.final_target})"
    )
    print()
    print(d.table())
    out.mkdir(parents=True, exist_ok=True)
    plot_gearbox_layout(d, out / "gearbox_layout.png")
    export_dxf(d, out / "gearbox_profiles.dxf")


def _dashboard(path: Path) -> None:
    from brakelab.dashboard import write

    data = write(path)
    print(
        f"Dashboard data written to {path} ({path.stat().st_size / 1024:.0f} kB): Bathurst "
        f"{data['laps']['bathurst']['lap_time_s']:.1f} s, open docs/dashboard/index.html "
        f"through a local server (python -m http.server -d docs/dashboard)"
    )


def _hil(out: Path) -> None:
    from brakelab.plotting import plot_hil_back_to_back, plot_hil_faults
    from brakelab.scenarios_hil import back_to_back, fault_cases

    b2b = back_to_back()
    print(
        f"Back-to-back, C controller over CAN vs Python reference: max difference "
        f"{b2b.max_regen_diff:.0f} N regen, {b2b.max_caliper_diff:.0f} N caliper "
        f"({100 * max(b2b.max_regen_diff, b2b.max_caliper_diff) / b2b.peak_rear:.1f}% of peak "
        f"rear force); peak rearward balance error {b2b.c.peak_rearward:.2f} pp "
        f"(reference {b2b.python.peak_rearward:.2f} pp)"
    )
    plot_hil_back_to_back(b2b, out / "hil_back_to_back.png")
    cases = fault_cases()
    print()
    print(
        "| Fault | Detected (DEGRADED) | SAFE | Rearward peak, safety on / off | "
        "Forward peak, on / off |"
    )
    print("|---|---:|---:|---:|---:|")
    for c in cases:
        deg = "-" if c.degraded_after_ms is None else f"{c.degraded_after_ms:.0f} ms"
        safe = "-" if c.safe_after_ms is None else f"{c.safe_after_ms:.0f} ms"
        print(
            f"| {c.name} | {deg} | {safe} | {c.with_safety.peak_rearward:.1f} / "
            f"{c.without_safety.peak_rearward:.1f} pp | {c.with_safety.peak_forward:.1f} / "
            f"{c.without_safety.peak_forward:.1f} pp |"
        )
    plot_hil_faults(cases, out / "hil_faults.png")


def _health(out: Path) -> None:
    from brakelab.bench import CRACKED_GEAR, Fault, run_bench
    from brakelab.plotting import (
        plot_classifier,
        plot_detection,
        plot_fault_signatures,
        plot_run_to_failure,
    )
    from brakelab.scenarios_health import (
        FAULTS,
        classify,
        run_to_failure,
        severity_sweep,
        train_detector,
    )

    tr = train_detector()
    print(
        f"Detector trained on healthy data; false-alarm rate on a new healthy run: "
        f"{100 * tr.model.alarms(tr.healthy_test).mean():.2f}%"
    )
    points = severity_sweep(tr)
    sevs = sorted({p.severity for p in points})
    print()
    print("Detection ROC AUC (load-normalised Mahalanobis / raw isolation forest):")
    print("| Fault | " + " | ".join(f"severity {s:g}" for s in sevs) + " |")
    print("|---|" + "---:|" * len(sevs))
    for kind in FAULTS:
        row = [p for p in points if p.fault == kind]
        print(
            f"| {kind} | " + " | ".join(f"{p.auc:.2f} / {p.baseline_auc:.2f}" for p in row) + " |"
        )
    plot_detection(points, out / "health_detection.png")

    result = classify(tr)
    print()
    print(f"Fault classifier accuracy on unseen severities: {100 * result.accuracy:.1f}%")
    for label, rec in result.recall.items():
        print(f"  recall {label}: {100 * rec:.0f}%")
    plot_classifier(result, out / "health_classifier.png")

    print()
    print("| Fault (run to failure) | Alarm on lap | Severity then | Gear named |")
    print("|---|---:|---:|---|")
    rtf = [run_to_failure(tr, kind) for kind in FAULTS]
    for r in rtf:
        lap = "-" if r.detected_lap is None else str(r.detected_lap + 1)  # laps numbered from 1
        sev = "-" if r.detected_severity is None else f"{r.detected_severity:.2f}"
        gear = str(r.detected_gear) if r.detected_gear else "all gears"
        print(f"| {r.fault} | {lap} | {sev} | {gear} |")
    plot_run_to_failure(rtf, out / "health_run_to_failure.png")

    healthy = run_bench(tr.lap, 1, seed=7)
    crack = run_bench(tr.lap, 1, Fault("tooth_crack", 0.6), seed=7)
    bearing = run_bench(tr.lap, 1, Fault("bearing", 0.5), seed=7)
    in_gear = [i for i in range(len(healthy.gear)) if healthy.gear[i] == CRACKED_GEAR]
    i = max(in_gear, key=lambda k: healthy.torque[k])
    plot_fault_signatures(healthy, crack, bearing, i, out / "health_signatures.png")


def _bbw(out: Path) -> None:
    from brakelab.plotting import plot_bbw_transient, plot_bbw_zone, plot_rear_disc
    from brakelab.scenarios_bbw import blend_rows, disc_traces, hairpin_blends, transient_study

    print(
        "| Track | Recovery | Brakes | Harvested (MJ) | Regen share of rear | "
        "Max balance shift | Rear overload | Rear disc mean / max |"
    )
    print("|---|---|---|---:|---:|---:|---:|---:|")
    for r in blend_rows():
        print(
            f"| {r.track} | {r.rules} | {r.system} | {r.harvested_mj:.2f} | "
            f"{100 * r.regen_share:.0f}% | {r.max_balance_shift:.1f} pp | "
            f"{100 * r.rear_overload:+.0f}% | {r.disc_mean:.0f} / {r.disc_max:.0f} °C |"
        )
    res, window, conv, bbw = hairpin_blends()
    plot_bbw_zone(res, window, conv, bbw, out / "bbw_zone.png")
    transients, sweep = transient_study()
    print()
    print("| Caliper time constant | Friction fills the gap | Regen trims the caliper |")
    print("| ---: | ---: | ---: |")
    for tau, fric, trim in sweep:
        print(f"| {tau * 1000:.0f} ms | {fric:.2f} pp | {trim:.2f} pp |")
    plot_bbw_transient(transients, sweep, out / "bbw_transient.png")
    plot_rear_disc(disc_traces(), out / "rear_disc.png")


def _bathurst(out: Path) -> None:
    from brakelab.plotting import plot_bathurst
    from brakelab.scenarios_bathurst import REFERENCE_LAPS, bathurst_study, fmt_lap
    from brakelab.tracks import BATHURST_CORNERS

    laps = bathurst_study()
    track = laps[0].hilly.track
    print(
        f"{track.name}: {track.length:.0f} m, "
        f"{track.elevation.max() - track.elevation.min():.0f} m of elevation, "
        f"steepest grade {100 * abs(track.grade).max():.0f} %"
    )
    print("| car | lap | flat track | climb vs flat | descent vs flat | top speed |")
    print("|---|---|---|---|---|---|")
    for lap in laps:
        print(
            f"| {lap.label} | {fmt_lap(lap.hilly.lap_time)} | {fmt_lap(lap.flat.lap_time)} | "
            f"{lap.climb_delta:+.2f} s | {lap.descent_delta:+.2f} s | "
            f"{lap.hilly.top_speed_kmh:.0f} km/h |"
        )
    print("Reference laps:")
    for name, t in REFERENCE_LAPS.items():
        print(f"  {fmt_lap(t)}  {name}")
    print("Speed at each corner (km/h, race car / road car):")
    for name, s in BATHURST_CORNERS.items():
        print(f"  {name}: {laps[0].speed_at(s):.0f} / {laps[1].speed_at(s):.0f}")
    plot_bathurst(laps, BATHURST_CORNERS, out / "bathurst.png")


def _lap(out: Path) -> None:
    res = base_lap()
    print(
        f"{res.track.name}: {res.track.length:.0f} m, lap {res.lap_time:.2f} s, "
        f"top {res.top_speed_kmh:.0f} km/h, slowest {res.v.min() * 3.6:.0f} km/h, "
        f"{res.upshifts} upshifts, {res.downshifts} downshifts"
    )
    print(f"Peak lateral {res.ay.max() / 9.81:.2f} g, peak braking {-res.ax.min() / 9.81:.2f} g")
    plot_lap_overview(res, out / "lap_overview.png")

    split = rear_braking_split(res)
    print(
        f"Engine braking covers {split.mean_engine_share:.0%} of rear braking on average "
        f"and up to {split.peak_engine_share:.0%} while still braking hard."
    )
    plot_braking_zone(res, split, braking_zone_window(res), out / "braking_zone.png")
    print("\n| Downshift rpm | Mean engine share | Peak engine share |\n| ---: | ---: | ---: |")
    for rpm, mean, peak in downshift_sweep():
        print(f"| {rpm:,.0f} | {mean:.0%} | {peak:.0%} |")

    costs = shift_time_lap_cost()
    print("\n| Torque gap per upshift (ms) | Lap time lost (s) |\n| ---: | ---: |")
    for st, c in costs:
        print(f"| {st * 1000:.0f} | {c:.3f} |")
    best, points = gearing_study()
    worst = max(points, key=lambda p: p.lap_time)
    print(
        f"\nBest gearing: first gear to {best.v_first_kmh:.0f} km/h, top gear to "
        f"{best.v_top_kmh:.0f} km/h, progression {best.progression:+.1f}: {best.lap_time:.3f} s. "
        f"Worst in the grid: {worst.lap_time:.3f} s."
    )
    plot_gearing(points, costs, out / "gearing.png")


def _correlate(args) -> None:
    from brakelab.laptime import RACE_LAP_CAR
    from brakelab.telemetry import correlate_lap, load_fastf1_lap

    measured = load_fastf1_lap(args.year, args.event, args.session, args.driver)
    sim, corr = correlate_lap(RACE_LAP_CAR, measured)
    print(f"{measured.label}: measured {measured.lap_time:.3f} s, model {sim.lap_time:.3f} s")
    print(
        f"Speed RMSE {corr.rmse_kmh:.1f} km/h, mean error {corr.mean_error_kmh:+.1f} km/h, "
        f"top speed error {corr.top_speed_error_kmh:+.1f} km/h, "
        f"slowest corner error {corr.min_speed_error_kmh:+.1f} km/h"
    )
    name = f"correlation_{args.year}_{args.event.lower().replace(' ', '_')}.png"
    plot_correlation(corr, args.out / name, f"BrakeLab against {measured.label}")
