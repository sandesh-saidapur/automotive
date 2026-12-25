"""Figures for the README and reports."""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from brakelab.scenarios import ComparisonRow  # noqa: E402
from brakelab.simulation import SimResult  # noqa: E402
from brakelab.tyre import SURFACES  # noqa: E402

COLORS = {
    "No ABS": "#9a9a9a",
    "Rule-based ABS": "#e07b39",
    "PI slip control": "#2a6fdb",
    "PI slip control, known surface": "#1b9e77",
}


def plot_tyre_curves(path: Path) -> None:
    """Friction coefficient against slip for every surface, with the peak marked."""
    slip = np.linspace(0, 1, 500)
    fig, ax = plt.subplots(figsize=(7, 4.2))
    for tyre in SURFACES.values():
        mu = [tyre.friction(s) for s in slip]
        (line,) = ax.plot(slip, mu, label=tyre.name, lw=2)
        s_opt, mu_opt = tyre.peak()
        ax.plot(s_opt, mu_opt, "o", color=line.get_color())
    ax.set_xlabel("Longitudinal slip (0 = rolling, 1 = locked)")
    ax.set_ylabel("Friction coefficient \u03bc")
    ax.set_title("Pacejka Magic Formula: grip peaks at a different slip on each surface")
    ax.grid(alpha=0.3)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_stop(results: list[SimResult], path: Path, title: str) -> None:
    """Speed, slip and brake torque over time for several controllers."""
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    for r in results:
        c = COLORS.get(r.controller)
        axes[0].plot(r.t, r.v * 3.6, color=c, lw=1.8, label=r.controller)
        axes[1].plot(r.t, r.slip, color=c, lw=1.2)
        axes[2].plot(r.t, r.torque, color=c, lw=1.2)
    axes[0].set_ylabel("Vehicle speed (km/h)")
    axes[1].set_ylabel("Slip")
    axes[2].set_ylabel("Brake torque (N\u00b7m)")
    axes[2].set_xlabel("Time (s)")
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].legend(frameon=False)
    axes[0].set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_distance_bars(rows: list[ComparisonRow], path: Path) -> None:
    """Stopping distance per surface and controller, as a share of the ideal."""
    surfaces = list(dict.fromkeys(r.surface for r in rows))
    controllers = list(dict.fromkeys(r.controller for r in rows))
    width = 0.8 / len(controllers)
    x = np.arange(len(surfaces))
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for i, c in enumerate(controllers):
        vals = [
            next(r.vs_ideal for r in rows if r.surface == s and r.controller == c) * 100
            for s in surfaces
        ]
        ax.bar(
            x + (i - (len(controllers) - 1) / 2) * width, vals, width, label=c, color=COLORS.get(c)
        )
    ax.axhline(0, color="black", lw=0.8)
    ax.set_xticks(x, surfaces)
    ax.set_ylabel("Stopping distance vs. ideal (%)")
    ax.set_title("Stopping distance from 100 km/h, relative to a perfect stop at peak grip")
    ax.grid(axis="y", alpha=0.3)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Phase 2
# ---------------------------------------------------------------------------


def plot_balance_sweep(points, migration, ideal: float, path: Path, title: str) -> None:
    """Braking distance against fixed brake balance, rear-limited region shaded."""
    b = np.array([p.balance for p in points]) * 100
    d = np.array([p.distance for p in points])
    rear = np.array([p.rear_limited > 0.5 for p in points])
    fig, ax = plt.subplots(figsize=(8, 4.2))
    if rear.any():
        ax.axvspan(b.min() - 0.5, b[rear].max() + 0.5, color="#d62728", alpha=0.08)
        ax.text(
            b.min() + 0.3,
            d.max(),
            "rear axle locks first\n(car wants to spin)",
            va="top",
            fontsize=9,
            color="#a11d1d",
        )
    ax.plot(b, d, "o-", color="#2a6fdb", lw=2, label="fixed balance")
    ax.axhline(
        migration.distance,
        color="#1b9e77",
        ls="--",
        label=f"ideal balance at every speed: {migration.distance:.1f} m",
    )
    ax.axvline(ideal * 100, color="gray", lw=0.8)
    ax.set_xlabel("Brake balance, front share (%)")
    ax.set_ylabel("Braking distance (m)")
    ax.set_title(title)
    ax.grid(alpha=0.3)
    ax.legend(frameon=False, loc="upper center")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_axle_loads(result, balance_curves: dict, path: Path) -> None:
    """Axle loads during a race-car stop, and ideal balance against speed."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    v = result.v * 3.6
    ax1.plot(v, result.load_front / 1000, color="#2a6fdb", lw=2, label="front axle")
    ax1.plot(v, result.load_rear / 1000, color="#e07b39", lw=2, label="rear axle")
    ax1.invert_xaxis()
    ax1.set_xlabel("Speed during the stop (km/h)")
    ax1.set_ylabel("Normal load (kN)")
    ax1.set_title(f"Race car braking from {v[0]:.0f} km/h: downforce fades as speed drops")
    ax1.grid(alpha=0.3)
    ax1.legend(frameon=False)
    for label, (speeds, values) in balance_curves.items():
        ax2.plot(speeds, np.array(values) * 100, lw=2, label=label)
    ax2.set_xlabel("Speed (km/h)")
    ax2.set_ylabel("Ideal brake balance, front (%)")
    ax2.set_title("Ideal balance at the grip limit")
    ax2.grid(alpha=0.3)
    ax2.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_temperature_run(zones, window: tuple[float, float] | None, path: Path, title: str) -> None:
    """Disc temperatures across a run of braking zones, plus distance per zone."""
    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(10, 6.5), sharex=False, gridspec_kw={"height_ratios": [2, 1]}
    )
    for z in zones:
        t = z.start_time + z.result.t
        ax1.plot(t, z.result.temp_front, color="#2a6fdb", lw=1.5)
        ax1.plot(t, z.result.temp_rear, color="#e07b39", lw=1.5)
    ax1.plot([], [], color="#2a6fdb", label="front discs")
    ax1.plot([], [], color="#e07b39", label="rear discs")
    if window:
        ax1.axhspan(*window, color="#1b9e77", alpha=0.08, label="full-friction window")
    ax1.set_xlabel("Time (s), braking only")
    ax1.set_ylabel("Disc temperature (\u00b0C)")
    ax1.set_title(title)
    ax1.grid(alpha=0.3)
    ax1.legend(frameon=False, loc="lower right")

    idx = np.arange(len(zones))
    ax2.bar(idx, [z.distance for z in zones], color="#9a9a9a")
    ax2.set_xticks(
        idx,
        [
            f"L{z.lap + 1}.{z.zone + 1}"
            if len({q.lap for q in zones}) > 1 and any(q.zone for q in zones)
            else f"{z.lap + 1}"
            for z in zones
        ],
        fontsize=7,
        rotation=90 if len(zones) > 15 else 0,
    )
    ax2.set_ylabel("Braking distance (m)")
    ax2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Phase 2b
# ---------------------------------------------------------------------------

SWERVE_COLORS = ["#9a9a9a", "#1b9e77", "#d62728"]


def plot_swerve(results: dict, path: Path, title: str) -> None:
    """Ground paths with car outlines every 0.4 s, plus body slip angle against time."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.6), gridspec_kw={"width_ratios": [2, 1]})
    for color, (label, r) in zip(SWERVE_COLORS, results.items(), strict=False):
        ax1.plot(r.x, r.y, color=color, lw=2, label=label)
        step = max(1, int(0.4 / (r.t[1] - r.t[0])))
        for k in range(0, len(r.t), step):
            dx, dy = 2.2 * math.cos(r.psi[k]), 2.2 * math.sin(r.psi[k])
            ax1.annotate(
                "",
                xy=(r.x[k] + dx, r.y[k] + dy),
                xytext=(r.x[k] - dx, r.y[k] - dy),
                arrowprops={"arrowstyle": "-|>", "color": color, "lw": 1.4},
            )
        ax2.plot(r.t, r.sideslip_deg, color=color, lw=2)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel("Distance along the road (m)")
    ax1.set_ylabel("Sideways (m)")
    ax1.set_title(title)
    ax1.grid(alpha=0.3)
    ax1.legend(frameon=False, loc="upper left")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Body slip angle (deg)")
    ax2.set_title("Body slip angle: large means the car slides")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_stability_map(smap, path: Path) -> None:
    """Heat map of peak body slip angle against brake balance and pedal force."""
    fig, ax = plt.subplots(figsize=(8, 4.8))
    data = np.minimum(smap.max_sideslip, 20.0)
    b = smap.balances * 100
    p = smap.pedal_fractions * 100
    mesh = ax.pcolormesh(b, p, data, shading="nearest", cmap="RdYlGn_r", vmin=0, vmax=20)
    cs = ax.contour(b, p, smap.max_sideslip, levels=[15.0], colors="black", linewidths=1.5)
    ax.clabel(cs, fmt="spin", fontsize=9)
    fig.colorbar(mesh, ax=ax, label="Peak body slip angle (deg, capped at 20)")
    ax.set_xlabel("Brake balance, front share (%)")
    ax.set_ylabel("Pedal, share of full brake torque (%)")
    ax.set_title(
        f"Race car braking in a {smap.lateral_g:.1f} g corner at "
        f"{smap.speed_kmh:.0f} km/h: where it spins"
    )
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_balance_migration(curves: dict, path: Path) -> None:
    """Ideal brake balance against speed, with and without tyre load sensitivity."""
    fig, ax = plt.subplots(figsize=(8, 4.2))
    styles = [("#2a6fdb", "-"), ("#2a6fdb", "--"), ("#e07b39", "-"), ("#e07b39", "--")]
    for (label, (speeds, values)), (color, style) in zip(curves.items(), styles, strict=False):
        ax.plot(speeds, np.array(values) * 100, style, color=color, lw=2, label=label)
    ax.set_xlabel("Speed (km/h)")
    ax.set_ylabel("Ideal brake balance, front (%)")
    ax.set_title("Tyre load sensitivity makes the ideal balance move with speed")
    ax.grid(alpha=0.3)
    ax.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Phase 3
# ---------------------------------------------------------------------------


def plot_acceleration(r, path: Path, title: str) -> None:
    """Speed with gear, engine speed and shaft torque during a full-throttle run."""
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    axes[0].plot(r.t, r.u * 3.6, color="#2a6fdb", lw=2)
    ax_g = axes[0].twinx()
    ax_g.step(r.t, r.gear, color="#9a9a9a", lw=1.2, where="post")
    ax_g.set_ylabel("Gear", color="#6b6b6b")
    axes[0].set_ylabel("Speed (km/h)")
    axes[1].plot(r.t, r.engine_rpm, color="#e07b39", lw=1.5)
    axes[1].set_ylabel("Engine speed (rpm)")
    axes[2].plot(r.t, r.shaft_torque, color="#1b9e77", lw=1.2)
    axes[2].set_ylabel("Drive shaft torque (N\u00b7m)")
    axes[2].set_xlabel("Time (s)")
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_shift_shock(results: dict, path: Path, shift_index: int = 1) -> None:
    """Shaft torque around one upshift, conventional against seamless."""
    fig, ax = plt.subplots(figsize=(9, 4.2))
    colors = {0.0: "#1b9e77"}
    for st, r in results.items():
        t0 = r.shift_times[shift_index]
        window = (r.t > t0 - 0.3) & (r.t < t0 + 1.0)
        label = "seamless shift" if st == 0 else f"conventional shift ({st * 1000:.0f} ms)"
        ax.plot(
            (r.t[window] - t0) * 1000,
            r.shaft_torque[window],
            lw=1.6,
            color=colors.get(st, "#d62728"),
            label=label,
        )
    ax.axvline(0, color="gray", lw=0.8)
    ax.set_xlabel(f"Time from the {shift_index + 1}-{shift_index + 2} upshift (ms)")
    ax.set_ylabel("Drive shaft torque (N\u00b7m)")
    ax.set_title("Road car: torque gap and shaft ringing during an upshift")
    ax.grid(alpha=0.3)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_shift_sweeps(rpm_points, time_sweeps: dict, path: Path) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    ax1.plot(
        [p.value for p in rpm_points], [p.time for p in rpm_points], "o-", color="#2a6fdb", lw=2
    )
    best = min(rpm_points, key=lambda p: p.time)
    ax1.plot(best.value, best.time, "o", color="#d62728", ms=9)
    ax1.annotate(
        f"best: {best.value:,.0f} rpm",
        (best.value, best.time),
        textcoords="offset points",
        xytext=(0, 12),
        ha="center",
    )
    ax1.set_xlabel("Upshift engine speed (rpm)")
    ax1.set_ylabel("Time 100-300 km/h (s)")
    ax1.set_title("Race car: when to change up")
    ax1.grid(alpha=0.3)
    for label, pts in time_sweeps.items():
        ax2.plot([p.value * 1000 for p in pts], [p.time for p in pts], "o-", lw=2, label=label)
    ax2.set_xlabel("Torque interruption per shift (ms)")
    ax2.set_ylabel("Time lost against seamless (s)")
    ax2.set_title("What every millisecond of shift costs")
    ax2.grid(alpha=0.3)
    ax2.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_split_grip(results: dict, path: Path) -> None:
    names = list(results)
    times = [results[n].t[-1] for n in names]
    yaw = [results[n].mean_yaw_moment() / 1000 for n in names]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 3.8))
    ax1.bar(names, times, color=["#9a9a9a", "#2a6fdb", "#e07b39"])
    ax1.set_ylabel("Time to 60 km/h (s)")
    ax1.set_title("Traction: left rear on ice, right on dry")
    ax2.bar(names, yaw, color=["#9a9a9a", "#2a6fdb", "#e07b39"])
    ax2.set_ylabel("Mean yaw moment (kN\u00b7m)")
    ax2.set_title("Stability: how hard the car pulls sideways")
    for ax in (ax1, ax2):
        ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Phase 4
# ---------------------------------------------------------------------------


def plot_lap_overview(res, path: Path) -> None:
    """Track map coloured by speed, and speed and gear against distance."""
    fig = plt.figure(figsize=(12, 4.8))
    ax1 = fig.add_subplot(1, 2, 1)
    sc = ax1.scatter(res.track.x, res.track.y, c=res.v * 3.6, s=4, cmap="viridis")
    ax1.plot(res.track.x[0], res.track.y[0], "s", color="#d62728", ms=8)
    ax1.set_aspect("equal")
    ax1.axis("off")
    fig.colorbar(sc, ax=ax1, label="Speed (km/h)", shrink=0.8)
    ax1.set_title(f"{res.track.name}: {res.lap_time:.2f} s, top speed {res.top_speed_kmh:.0f} km/h")
    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(res.track.s, res.v * 3.6, color="#2a6fdb", lw=1.6)
    ax2.set_xlabel("Distance (m)")
    ax2.set_ylabel("Speed (km/h)")
    ax2.grid(alpha=0.3)
    axg = ax2.twinx()
    axg.step(res.track.s, res.gear, color="#9a9a9a", lw=1, where="post")
    axg.set_ylabel("Gear", color="#6b6b6b")
    axg.set_ylim(0, 9)
    ax2.set_title("Speed and gear around the lap")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_braking_zone(res, split, window, path: Path) -> None:
    """Hairpin braking zone: speed, gear, rpm and where the rear braking comes from."""
    s = res.track.s[window]
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    axes[0].plot(s, res.v[window] * 3.6, color="#2a6fdb", lw=2)
    axes[0].set_ylabel("Speed (km/h)")
    axg = axes[0].twinx()
    axg.step(s, res.gear[window], color="#9a9a9a", where="post")
    axg.set_ylabel("Gear", color="#6b6b6b")
    axes[1].plot(s, res.rpm[window], color="#e07b39", lw=1.6)
    axes[1].set_ylabel("Engine speed (rpm)")
    eng = split.engine[window] / 1000
    rear = split.rear_force[window] / 1000
    axes[2].fill_between(s, 0, eng, color="#e07b39", alpha=0.7, label="engine braking")
    axes[2].fill_between(
        s, eng, rear, color="#2a6fdb", alpha=0.5, label="rear friction brake must add"
    )
    axes[2].set_ylabel("Rear braking force (kN)")
    axes[2].set_xlabel("Distance (m)")
    axes[2].legend(frameon=False, loc="upper left")
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].set_title("Braking into the hairpin: downshifts and engine braking")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_gearing(points, shift_costs, path: Path) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    tops = sorted({p.v_top_kmh for p in points})
    for v1 in sorted({p.v_first_kmh for p in points}):
        best = [
            min(p.lap_time for p in points if p.v_first_kmh == v1 and p.v_top_kmh == vt)
            for vt in tops
        ]
        ax1.plot(tops, best, "o-", lw=1.6, label=f"first gear to {v1:.0f} km/h")
    ax1.set_xlabel("Speed on the limiter in top gear (km/h)")
    ax1.set_ylabel("Lap time (s)")
    ax1.set_title("Gear the top end to the longest straight")
    ax1.grid(alpha=0.3)
    ax1.legend(frameon=False, fontsize=8)
    ax2.bar(
        [f"{st * 1000:.0f}" for st, _ in shift_costs], [c for _, c in shift_costs], color="#2a6fdb"
    )
    ax2.set_xlabel("Torque gap per upshift (ms)")
    ax2.set_ylabel("Lap time lost (s)")
    ax2.set_title("Shift time cost per lap")
    ax2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_correlation(corr, path: Path, title: str) -> None:
    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(10, 6), sharex=True, gridspec_kw={"height_ratios": [2, 1]}
    )
    ax1.plot(corr.s, corr.v_meas * 3.6, color="#9a9a9a", lw=1.6, label="measured")
    ax1.plot(corr.s, corr.v_sim * 3.6, color="#2a6fdb", lw=1.6, label="BrakeLab")
    ax1.set_ylabel("Speed (km/h)")
    ax1.legend(frameon=False)
    ax1.grid(alpha=0.3)
    ax1.set_title(title)
    ax2.plot(corr.s, (corr.v_sim - corr.v_meas) * 3.6, color="#d62728", lw=1)
    ax2.axhline(0, color="black", lw=0.8)
    ax2.set_ylabel("Model minus measured (km/h)")
    ax2.set_xlabel("Distance (m)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_bathurst(laps, corners: dict, path: Path) -> None:
    """Mount Panorama: track map by speed, elevation profile, and both cars' speeds."""
    race = laps[0].hilly
    track = race.track
    fig = plt.figure(figsize=(13, 7.5))
    grid = fig.add_gridspec(2, 2, width_ratios=[1, 1.5], height_ratios=[1, 1.2])
    ax_map = fig.add_subplot(grid[:, 0])
    sc = ax_map.scatter(track.x, track.y, c=race.v * 3.6, s=5, cmap="viridis")
    ax_map.plot(track.x[0], track.y[0], "s", color="#d62728", ms=8)
    for name, s in corners.items():
        i = int(round(s / track.ds)) % len(track.s)
        # Push each label outwards from the middle of the track so they don't overlap.
        dx, dy = track.x[i] - track.x.mean(), track.y[i] - track.y.mean()
        norm = math.hypot(dx, dy) or 1.0
        ax_map.annotate(
            name,
            (track.x[i], track.y[i]),
            fontsize=8,
            xytext=(10 * dx / norm, 10 * dy / norm),
            textcoords="offset points",
            ha="left" if dx > 0 else "right",
            va="bottom" if dy > 0 else "top",
        )
    ax_map.set_aspect("equal")
    ax_map.axis("off")
    fig.colorbar(sc, ax=ax_map, label="Race car speed (km/h)", shrink=0.6, location="bottom")
    ax_map.set_title(f"{track.name}, {track.length / 1000:.2f} km")

    ax_z = fig.add_subplot(grid[0, 1])
    ax_z.fill_between(track.s, 0, track.elevation, color="#b9a37e", alpha=0.6)
    ax_z.plot(track.s, track.elevation, color="#7a6440", lw=1.2)
    for name, s in corners.items():
        z = float(np.interp(s, track.s, track.elevation))
        ax_z.annotate(
            name,
            (s, z),
            fontsize=7,
            rotation=60,
            xytext=(0, 6),
            textcoords="offset points",
            ha="left",
        )
    ax_z.set_ylabel("Height above Murray's (m)")
    ax_z.set_ylim(0, track.elevation.max() * 1.6)
    ax_z.grid(alpha=0.3)
    ax_z.set_title("Elevation: up the Mountain Straight, across the top, down Conrod")

    ax_v = fig.add_subplot(grid[1, 1], sharex=ax_z)
    colors = ["#2a6fdb", "#e07b39"]
    for lap, color in zip(laps, colors, strict=False):
        m, sec = divmod(lap.hilly.lap_time, 60)
        ax_v.plot(
            track.s,
            lap.hilly.v * 3.6,
            color=color,
            lw=1.5,
            label=f"{lap.label}: {int(m)}:{sec:06.3f}",
        )
    ax_v.set_xlabel("Distance from the start line (m)")
    ax_v.set_ylabel("Speed (km/h)")
    ax_v.set_ylim(0, max(lap.hilly.v.max() for lap in laps) * 3.6 * 1.2)
    ax_v.grid(alpha=0.3)
    ax_v.legend(frameon=False, loc="upper left", fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_bbw_zone(res, window, conv, bbw, path: Path) -> None:
    """Hairpin zone, 2026 rules: who brakes the rear axle, and where the balance goes."""
    # Crop to the braking itself, with a little either side.
    idx = np.flatnonzero(window)
    brk = idx[bbw.total[idx] > 0]
    window = np.zeros_like(window)
    window[max(brk[0] - 15, 0) : brk[-1] + 15] = True
    s = res.track.s[window]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    parts = [
        (bbw.engine[window] / 1000, "engine braking", "#e07b39"),
        (bbw.regen[window] / 1000, "MGU-K regen", "#2ca02c"),
        (bbw.friction_rear[window] / 1000, "rear friction brake", "#2a6fdb"),
    ]
    bottom = np.zeros_like(s)
    for y, label, color in parts:
        ax1.fill_between(s, bottom, bottom + y, color=color, alpha=0.75, label=label, lw=0)
        bottom = bottom + y
    ax1.plot(s, bbw.rear_target[window] / 1000, color="k", lw=1.2, ls="--", label="rear target")
    ax1.set_ylabel("Rear braking force (kN)")
    ax1.legend(frameon=False, loc="upper right", fontsize=8)
    ax1.set_title("Brake-by-wire into the hairpin (2026 rules): regen first, friction tops up")
    ax2.plot(
        s, conv.actual_balance[window] * 100, color="#d62728", lw=1.6, label="conventional brakes"
    )
    ax2.plot(s, bbw.actual_balance[window] * 100, color="#2a6fdb", lw=1.6, label="brake-by-wire")
    ax2.axhline(bbw.balance * 100, color="k", lw=0.8, ls=":")
    ax2.set_ylabel("Front share of braking (%)")
    ax2.set_xlabel("Distance (m)")
    ax2.legend(frameon=False, loc="lower left", fontsize=8)
    for ax in (ax1, ax2):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_bbw_transient(transients: dict, sweep, path: Path) -> None:
    """Rear axle through the hairpin zone with a 30 ms caliper: the two controllers."""
    fig = plt.figure(figsize=(12, 6.5))
    grid = fig.add_gridspec(2, 2, width_ratios=[2.2, 1])
    colors = {"friction fills the gap": "#d62728", "regen trims the caliper": "#2a6fdb"}
    any_tr = next(iter(transients.values()))
    ax_f = fig.add_subplot(grid[0, 0])
    ax_f.plot(any_tr.t, any_tr.rear_target / 1000, color="k", lw=1, ls="--", label="rear target")
    ax_f.plot(any_tr.t, any_tr.engine / 1000, color="#e07b39", lw=1.2, label="engine braking")
    for name, tr in transients.items():
        ax_f.plot(
            tr.t, tr.regen / 1000, color=colors[name], lw=1, alpha=0.8, label=f"regen ({name})"
        )
    ax_f.set_ylabel("Rear force (kN)")
    ax_f.legend(frameon=False, fontsize=7, loc="upper right")
    ax_f.grid(alpha=0.3)
    ax_f.set_title("Downshifts step the engine braking; the controller must cancel each step")
    ax_e = fig.add_subplot(grid[1, 0], sharex=ax_f)
    for name, tr in transients.items():
        ax_e.plot(
            tr.t,
            tr.balance_error,
            color=colors[name],
            lw=1.2,
            label=f"{name}: peak {tr.peak_rearward:.2f} pp rearwards",
        )
    ax_e.axhline(0, color="k", lw=0.6)
    ax_e.set_ylabel("Balance error (pp, + = rearwards)")
    ax_e.set_xlabel("Time in the braking zone (s)")
    ax_e.set_ylim(-3, 3)
    ax_e.legend(frameon=False, fontsize=8, loc="lower right")
    ax_e.grid(alpha=0.3)
    on = any_tr.t[any_tr.total > 0.02 * any_tr.total.max()]
    ax_f.set_xlim(on[0] - 0.3, on[-1] + 0.3)
    ax_s = fig.add_subplot(grid[:, 1])
    taus = [s[0] * 1000 for s in sweep]
    ax_s.plot(
        taus,
        [s[1] for s in sweep],
        "o-",
        color=colors["friction fills the gap"],
        label="friction fills the gap",
    )
    ax_s.plot(
        taus,
        [s[2] for s in sweep],
        "o-",
        color=colors["regen trims the caliper"],
        label="regen trims the caliper",
    )
    ax_s.set_xlabel("Caliper time constant (ms)")
    ax_s.set_ylabel("Peak rearward balance error (pp)")
    ax_s.set_ylim(bottom=0)
    ax_s.legend(frameon=False, fontsize=8)
    ax_s.grid(alpha=0.3)
    ax_s.set_title("A slower caliper only matters\nif regen doesn't cover for it")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_rear_disc(traces: dict, path: Path) -> None:
    fig, ax = plt.subplots(figsize=(10, 4.2))
    ax.axhspan(400, 900, color="#2ca02c", alpha=0.08, label="carbon working window")
    colors = ["#d62728", "#e07b39", "#2a6fdb"]
    for (name, (t, temp)), color in zip(traces.items(), colors, strict=False):
        ax.plot(t, temp, color=color, lw=1.2, label=name)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Rear disc temperature (°C)")
    ax.set_title("Rear carbon discs over five laps with brake-by-wire: more regen, colder brakes")
    ax.legend(frameon=False, fontsize=8, loc="upper left", ncol=2)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


FAULT_COLORS = {
    "healthy": "#7f7f7f",
    "tooth_crack": "#d62728",
    "wear": "#e07b39",
    "bearing": "#2a6fdb",
    "cooling": "#2ca02c",
}


def plot_fault_signatures(healthy, crack, bearing, i: int, path: Path) -> None:
    """What the faults look like: mesh sidebands for the crack, envelope peaks for the bearing."""
    from brakelab.health import snapshot_spectra

    h, c, b = (snapshot_spectra(r, i) for r in (healthy, crack, bearing))
    fig, axes = plt.subplots(1, 3, figsize=(14, 4))
    t = np.arange(healthy.vibration.shape[1]) / healthy.config.fs * 1000
    axes[0].plot(
        t,
        crack.vibration[i],
        color=FAULT_COLORS["tooth_crack"],
        lw=0.6,
        label="cracked 4th-gear tooth",
    )
    axes[0].plot(
        t, healthy.vibration[i], color=FAULT_COLORS["healthy"], lw=0.6, alpha=0.8, label="healthy"
    )
    axes[0].set_xlim(0, 15)
    axes[0].set_xlabel("Time (ms)")
    axes[0].set_ylabel("Acceleration (g)")
    axes[0].set_title("Raw vibration in 4th gear")
    axes[0].legend(frameon=False, fontsize=8, loc="upper right")

    fm, fs_ = float(h["f_mesh"]), float(h["f_shaft"])
    band = (h["freqs"] > fm - 6 * fs_) & (h["freqs"] < fm + 6 * fs_)
    axes[1].plot(
        h["freqs"][band] / 1000, h["spectrum"][band], color=FAULT_COLORS["healthy"], label="healthy"
    )
    axes[1].plot(
        c["freqs"][band] / 1000,
        c["spectrum"][band],
        color=FAULT_COLORS["tooth_crack"],
        label="cracked tooth",
        alpha=0.85,
    )
    for k in (-3, -2, -1, 1, 2, 3):
        axes[1].axvline((fm + k * fs_) / 1000, color="k", lw=0.5, ls=":")
    axes[1].set_yscale("log")
    axes[1].set_xlabel("Frequency (kHz)")
    axes[1].set_ylabel("Amplitude (g)")
    axes[1].set_title("Spectrum around the mesh tone:\nsidebands at mesh ± shaft speed")
    axes[1].legend(frameon=False, fontsize=8)

    bp = float(h["bpfo"])
    band = h["freqs"] < 5 * bp
    axes[2].plot(
        h["freqs"][band], h["envelope"][band], color=FAULT_COLORS["healthy"], label="healthy"
    )
    axes[2].plot(
        b["freqs"][band],
        b["envelope"][band],
        color=FAULT_COLORS["bearing"],
        label="outer-race defect",
        alpha=0.85,
    )
    for k in (1, 2, 3, 4):
        axes[2].axvline(k * bp, color="k", lw=0.5, ls=":")
    axes[2].set_xlabel("Frequency (Hz)")
    axes[2].set_ylabel("Envelope amplitude (g)")
    axes[2].set_title(
        "Envelope spectrum around the 9 kHz resonance:\npeaks at the ball-pass frequency"
    )
    axes[2].legend(frameon=False, fontsize=8)
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_detection(points, path: Path) -> None:
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for kind in dict.fromkeys(p.fault for p in points):
        pts = [p for p in points if p.fault == kind]
        sev = [p.severity for p in pts]
        ax.plot(
            sev,
            [p.auc for p in pts],
            "o-",
            color=FAULT_COLORS[kind],
            label=f"{kind.replace('_', ' ')}",
        )
        ax.plot(
            sev, [p.baseline_auc for p in pts], "o--", color=FAULT_COLORS[kind], alpha=0.45, lw=1
        )
    ax.plot([], [], "k-", label="load-normalised Mahalanobis")
    ax.plot([], [], "k--", alpha=0.45, label="isolation forest on raw features")
    ax.set_xlabel("Fault severity")
    ax.set_ylabel("Detection ROC AUC")
    ax.set_ylim(0.45, 1.02)
    ax.set_title("Detecting faults trained on healthy data only")
    ax.legend(frameon=False, fontsize=8, ncol=2, loc="lower right")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_classifier(result, path: Path) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.6), gridspec_kw={"width_ratios": [1.1, 1]})
    cm = result.confusion / np.maximum(result.confusion.sum(axis=1, keepdims=True), 1)
    ax1.imshow(cm, cmap="Blues", vmin=0, vmax=1)
    labels = [lab.replace("_", " ") for lab in result.labels]
    ax1.set_xticks(range(len(labels)), labels, rotation=30, ha="right")
    ax1.set_yticks(range(len(labels)), labels)
    for i in range(len(labels)):
        for j in range(len(labels)):
            ax1.text(
                j,
                i,
                f"{100 * cm[i, j]:.0f}",
                ha="center",
                va="center",
                color="white" if cm[i, j] > 0.6 else "black",
                fontsize=9,
            )
    ax1.set_xlabel("Predicted")
    ax1.set_ylabel("True")
    ax1.set_title(f"Fault classifier on unseen severities: {100 * result.accuracy:.0f}% accurate")
    imp = sorted(result.importance.items(), key=lambda kv: kv[1])[-9:]
    ax2.barh([k for k, _ in imp], [v for _, v in imp], color="#2a6fdb")
    ax2.set_xlabel("Random forest feature importance")
    ax2.set_title("What the classifier relies on")
    ax2.grid(alpha=0.3, axis="x")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_run_to_failure(results, path: Path) -> None:
    fig, axes = plt.subplots(1, len(results), figsize=(4 * len(results), 3.8), sharey=True)
    for ax, r in zip(np.atleast_1d(axes), results, strict=True):
        laps = np.arange(len(r.severity))
        ax.plot(laps, r.severity, color="k", lw=1, ls="--", label="damage (severity)")
        ax.plot(
            laps,
            r.worst_gear_alarms,
            color=FAULT_COLORS[r.fault],
            lw=1.8,
            label="alarm share (worst gear)",
        )
        ax.axhline(r.lap_threshold, color="#9a9a9a", lw=0.8, ls=":")
        if r.detected_lap is not None:
            ax.axvline(r.detected_lap, color=FAULT_COLORS[r.fault], lw=0.8)
            where = f", gear {r.detected_gear}" if r.detected_gear else ""
            ax.set_title(
                f"{r.fault.replace('_', ' ')}: lap {r.detected_lap}{where}\n"
                f"at severity {r.detected_severity:.2f}",
                fontsize=10,
            )
        ax.set_xlabel("Lap on the bench")
        ax.grid(alpha=0.3)
    np.atleast_1d(axes)[0].set_ylabel("Severity / alarm share")
    np.atleast_1d(axes)[0].legend(frameon=False, fontsize=7, loc="upper left")
    fig.suptitle("Run to failure: when the monitor raises the alarm", y=1.02)
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def plot_hil_back_to_back(b2b, path: Path) -> None:
    c, py = b2b.c, b2b.python
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
    on = c.t[c.total > 0.02 * c.total.max()]
    ax1.plot(c.t, c.rear_target / 1000, color="k", ls="--", lw=1, label="rear target")
    ax1.plot(
        py.t, py.regen / 1000, color="#2ca02c", lw=2.5, alpha=0.4, label="regen, Python reference"
    )
    ax1.plot(c.t, c.regen / 1000, color="#2ca02c", lw=1, label="regen, C controller over CAN")
    ax1.plot(
        py.t,
        py.friction_rear / 1000,
        color="#2a6fdb",
        lw=2.5,
        alpha=0.4,
        label="caliper, Python reference",
    )
    ax1.plot(c.t, c.caliper / 1000, color="#2a6fdb", lw=1, label="caliper, C controller over CAN")
    ax1.set_ylabel("Rear force (kN)")
    ax1.legend(frameon=False, fontsize=8, loc="upper right")
    ax1.set_title("Back-to-back: firmware in the loop against the reference model")
    ax2.plot(py.t, py.balance_error, color="#7f7f7f", lw=2.5, alpha=0.5, label="Python reference")
    ax2.plot(c.t, c.balance_error, color="#d62728", lw=1, label="C controller over CAN")
    ax2.set_ylim(-3, 3)
    ax2.axhline(0, color="k", lw=0.6)
    ax2.set_ylabel("Balance error (pp, + = rearwards)")
    ax2.set_xlabel("Time in the braking zone (s)")
    ax2.legend(frameon=False, fontsize=8, loc="lower right")
    ax2.set_xlim(on[0] - 0.2, on[-1] + 0.2)
    for ax in (ax1, ax2):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_hil_faults(cases, path: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True)
    for ax, case in zip(axes.ravel(), cases, strict=False):
        on, off = case.with_safety, case.without_safety
        ax.axvspan(case.start, case.start + 0.004, color="#9a9a9a", alpha=0.4)
        ax.plot(off.t, off.balance_error, color="#d62728", lw=1.2, label="no safety mechanisms")
        ax.plot(
            on.t,
            on.balance_error,
            color="#2a6fdb",
            lw=1.4,
            label="with E2E, timeouts, plausibility",
        )
        ts = on.first_time_in(3)
        if ts is not None:
            ax.axvline(ts, color="#2a6fdb", lw=0.8, ls=":")
            ax.text(
                ts + 0.02,
                0.92,
                f"SAFE after {1000 * (ts - case.start):.0f} ms",
                transform=ax.get_xaxis_transform(),
                fontsize=8,
                color="#2a6fdb",
            )
        ax.axhline(0, color="k", lw=0.6)
        ax.set_ylim(-30, 60)
        ax.set_title(case.name, fontsize=10)
        ax.grid(alpha=0.3)
    on0 = cases[0].with_safety
    active = on0.t[on0.total > 0.3 * on0.total.max()]
    for ax in axes[1]:
        ax.set_xlabel("Time in the braking zone (s)")
        ax.set_xlim(active[0] - 0.1, active[-1] + 0.1)
    for ax in axes[:, 0]:
        ax.set_ylabel("Balance error (pp, + = rearwards)")
    fig.suptitle("Fault injection on the CAN bus and the caliper (grey: fault starts)", y=1.03)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        frameon=False,
        fontsize=9,
        loc="upper center",
        ncol=2,
        bbox_to_anchor=(0.5, 1.0),
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def _gear_outline(z: int, module: float, cx: float, cy: float, phase: float = 0.0):
    from brakelab.gearbox_design import gear_profile

    pts = gear_profile(z, module, cx, cy, phase)
    return np.array([*pts, pts[0]])


def plot_gearbox_layout(design, path: Path) -> None:
    fig = plt.figure(figsize=(13, 6.2))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.7, 1])
    ax = fig.add_subplot(gs[0])
    a = design.centre_distance
    rules = design.rules
    x = 0.0
    colors = plt.cm.viridis(np.linspace(0.1, 0.85, len(design.pairs)))
    for i, (p, c) in enumerate(zip(design.pairs, colors, strict=True)):
        for yc, d in ((a, p.d_driver), (0.0, p.d_driven)):
            ax.add_patch(
                plt.Rectangle(
                    (x, yc - d / 2), p.face, d, facecolor=c, edgecolor="k", lw=0.6, alpha=0.75
                )
            )
        ax.text(x + p.face / 2, a + p.d_driver / 2 + 6, p.label, ha="center", fontsize=9)
        ax.text(
            x + p.face / 2,
            -p.d_driven / 2 - 9,
            f"{p.z_driver}:{p.z_driven}",
            ha="center",
            fontsize=7,
            rotation=90,
            va="top",
        )
        x += p.face + rules.gap
        if i % 2 == 1 and i < len(design.pairs) - 1:
            ax.add_patch(
                plt.Rectangle(
                    (x, -18),
                    rules.selector - rules.gap,
                    36,
                    facecolor="#cccccc",
                    edgecolor="k",
                    lw=0.5,
                    hatch="///",
                )
            )
            x += rules.selector - rules.gap + rules.gap
    length = x - rules.gap
    for yc, name in (
        (a, "input shaft (from clutch)"),
        (0.0, "output shaft (to drop gear and bevel)"),
    ):
        ax.plot([-25, length + 25], [yc, yc], color="k", lw=1, ls="-.")
        ax.text(-28, yc, name, ha="right", va="center", fontsize=8)
    ax.annotate(
        "",
        xy=(length + 15, a),
        xytext=(length + 15, 0),
        arrowprops={"arrowstyle": "<->", "lw": 0.8},
    )
    ax.text(length + 18, a / 2, f"{a:.0f} mm", va="center", fontsize=8)
    ax.set_xlim(-160, length + 50)
    ax.set_ylim(-max(p.d_driven for p in design.pairs) / 2 - 45, a + 80)
    ax.set_aspect("equal")
    ax.set_xlabel("Axial position (mm)")
    ax.set_yticks([])
    ax.set_title(
        f"Side section: 8 gear pairs, module {design.module:g} mm, "
        f"cluster {design.cluster_length:.0f} mm long (grey: selectors)",
        fontsize=10,
    )
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)

    ax2 = fig.add_subplot(gs[1])
    p1 = design.pairs[0]
    m = design.module
    # Phase the gears so a driver tooth sits in a driven gap at the mesh point.
    ph1 = -np.pi / 2 - 0.4 * 2 * np.pi / p1.z_driver
    ph2 = np.pi / 2 - 0.9 * 2 * np.pi / p1.z_driven
    ax2.plot(*_gear_outline(p1.z_driver, m, 0, a, ph1).T, color=colors[0], lw=1)
    ax2.plot(*_gear_outline(p1.z_driven, m, 0, 0, ph2).T, color=colors[0], lw=1)
    p8 = design.pairs[-1]
    for yc, d in ((a, p8.d_driver), (0.0, p8.d_driven)):
        ax2.add_patch(plt.Circle((0, yc), d / 2, fill=False, ls="--", color=colors[-1], lw=1))
    for yc in (a, 0):
        ax2.plot(0, yc, "k+", ms=10)
    ax2.text(0, a + p1.d_driver / 2 + 12, f"1st: {p1.z_driver} teeth", ha="center", fontsize=8)
    ax2.text(0, -p1.d_driven / 2 - 18, f"1st: {p1.z_driven} teeth", ha="center", fontsize=8)
    ax2.text(
        p8.d_driven / 2 + 4, 0, "8th pitch\ncircles", fontsize=7, color=colors[-1], va="center"
    )
    ax2.set_aspect("equal")
    ax2.axis("off")
    ax2.set_title("End view: 1st gear pair (teeth) and 8th (dashed)", fontsize=10)
    fig.suptitle(
        f"Race gearbox layout from the phase 4 ratios at {design.input_torque:.0f} N·m input "
        f"(engine + MGU-K)",
        y=0.98,
    )
    fig.tight_layout()
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
