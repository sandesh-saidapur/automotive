"""Data export for the web dashboard (phase 8).

``brakelab dashboard`` runs the headline scenario of each phase and writes one JSON file
that the static page in ``docs/dashboard/`` reads. Nothing runs in the browser except
drawing, so the page works on GitHub Pages with no server.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from brakelab import __version__

G = 9.81


def _r(a, nd: int = 2) -> list:
    return [round(float(x), nd) for x in np.asarray(a)]


def _pick(n: int, target: int) -> np.ndarray:
    step = max(1, n // target)
    idx = np.arange(0, n, step)
    if idx[-1] != n - 1:
        idx = np.append(idx, n - 1)
    return idx


def lap_data(points: int = 900) -> dict:
    from brakelab.bbw import RULES_2026, blend_lap
    from brakelab.laptime import GENERIC_CIRCUIT, RACE_LAP_CAR, simulate_lap
    from brakelab.scenarios_bathurst import ROAD_LAP_CAR
    from brakelab.tracks import BATHURST, BATHURST_CORNERS

    out = {}
    for key, track in (("generic", GENERIC_CIRCUIT), ("bathurst", BATHURST)):
        res = simulate_lap(RACE_LAP_CAR, track)
        road = simulate_lap(ROAD_LAP_CAR, track)
        blend = blend_lap(res, RACE_LAP_CAR, RULES_2026)
        i = _pick(len(track.s), points)
        split = blend.rear_energy_split
        out[key] = {
            "name": track.name,
            "length_m": round(float(track.s[-1]), 1),
            "lap_time_s": round(res.lap_time, 3),
            "road_lap_time_s": round(road.lap_time, 3),
            "top_speed_kmh": round(res.top_speed_kmh, 1),
            "harvest_mj": round(blend.harvested / 1e6, 2),
            "rear_energy_split": {k: round(float(v), 3) for k, v in split.items()},
            "s": _r(track.s[i], 1),
            "x": _r(track.x[i], 1),
            "y": _r(track.y[i], 1),
            "z": _r(track.elevation[i], 1),
            "t": _r(res.time[i], 3),
            "v_kmh": _r(res.v[i] * 3.6, 1),
            "gear": [int(g) for g in res.gear[i]],
            "rpm": _r(res.rpm[i], 0),
            "ax_g": _r(res.ax[i] / G, 2),
            "ay_g": _r(res.ay[i] / G, 2),
            "front_kn": _r(blend.friction_front[i] / 1000, 2),
            "rear_friction_kn": _r(blend.friction_rear[i] / 1000, 2),
            "engine_kn": _r(blend.engine[i] / 1000, 2),
            "regen_kn": _r(blend.regen[i] / 1000, 2),
            "corners": (
                {k: round(v, 1) for k, v in BATHURST_CORNERS.items()} if key == "bathurst" else {}
            ),
        }
    return out


def hil_data() -> dict:
    from brakelab.scenarios_hil import back_to_back, fault_cases

    b2b = back_to_back()
    cases = fault_cases()
    t = cases[0].with_safety.t
    active = t[cases[0].with_safety.total > 0.02 * cases[0].with_safety.total.max()]
    m = (t >= active[0] - 0.1) & (t <= active[-1] + 0.1)
    idx = np.flatnonzero(m)[::2]
    return {
        "back_to_back": {
            "max_regen_diff_n": round(b2b.max_regen_diff),
            "max_caliper_diff_n": round(b2b.max_caliper_diff),
            "peak_rear_n": round(b2b.peak_rear),
            "peak_rearward_pp": round(b2b.c.peak_rearward, 2),
            "reference_peak_rearward_pp": round(b2b.python.peak_rearward, 2),
        },
        "t": _r(t[idx], 3),
        "faults": [
            {
                "name": c.name,
                "start_s": round(c.start, 3),
                "degraded_ms": None if c.degraded_after_ms is None else round(c.degraded_after_ms),
                "safe_ms": None if c.safe_after_ms is None else round(c.safe_after_ms),
                "on_error_pp": _r(c.with_safety.balance_error[idx], 2),
                "off_error_pp": _r(c.without_safety.balance_error[idx], 2),
                "state": [int(s) for s in c.with_safety.state[idx]],
                "peak_rearward_on_pp": round(c.with_safety.peak_rearward, 2),
                "peak_rearward_off_pp": round(c.without_safety.peak_rearward, 2),
            }
            for c in cases
        ],
    }


def gearbox_data() -> dict:
    from brakelab.gearbox_design import design_gearbox_layout
    from brakelab.powertrain import RACE_ENGINE, RACE_GEARBOX, RACE_MGUK

    d = design_gearbox_layout(RACE_GEARBOX, RACE_ENGINE, RACE_MGUK)
    return {
        "module_mm": d.module,
        "centre_distance_mm": d.centre_distance,
        "cluster_length_mm": round(d.cluster_length, 1),
        "gear_mass_kg": round(d.gear_mass, 2),
        "input_torque_nm": round(d.input_torque),
        "bevel": [d.bevel_pinion, d.bevel_crown],
        "final_ratio": round(d.final_ratio, 3),
        "final_target": d.final_target,
        "gap_mm": d.rules.gap,
        "selector_mm": d.rules.selector,
        "pairs": [
            {
                "label": p.label,
                "z": [p.z_driver, p.z_driven],
                "ratio": round(p.ratio, 3),
                "target": p.target_ratio,
                "error_pct": round(100 * p.ratio_error, 2),
                "face_mm": round(p.face, 1),
                "d_mm": [round(p.d_driver, 1), round(p.d_driven, 1)],
                "bending_mpa": round(p.bending_stress(d.rules)),
                "contact_mpa": round(p.contact_stress(d.rules, d.material)),
            }
            for p in (*d.pairs, d.drop)
        ],
    }


def health_data(laps: int = 30) -> dict:
    from brakelab.scenarios_health import FAULTS, run_to_failure, train_detector

    tr = train_detector()
    out = []
    for kind in FAULTS:
        r = run_to_failure(tr, kind, laps=laps)
        out.append(
            {
                "fault": kind,
                "severity": _r(r.severity, 3),
                "alarm_fraction": _r(np.nan_to_num(r.alarm_fraction), 3),
                "worst_gear_fraction": _r(np.nan_to_num(np.nanmax(r.gear_alarms, axis=1)), 3),
                "detected_lap": r.detected_lap,
                "detected_gear": r.detected_gear,
                "lap_threshold": r.lap_threshold,
            }
        )
    return {"run_to_failure": out}


def build(health_laps: int = 30) -> dict:
    return {
        "version": __version__,
        "laps": lap_data(),
        "hil": hil_data(),
        "gearbox": gearbox_data(),
        "health": health_data(health_laps),
    }


def write(path: Path, health_laps: int = 30) -> dict:
    data = build(health_laps)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    return data
