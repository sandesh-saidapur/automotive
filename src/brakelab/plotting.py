"""Figures for the README and reports."""

from __future__ import annotations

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
