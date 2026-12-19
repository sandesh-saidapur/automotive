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
