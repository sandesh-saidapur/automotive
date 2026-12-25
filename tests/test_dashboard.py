"""Phase 8: the dashboard data and the page that reads it."""

import json
import re
from pathlib import Path

from brakelab.dashboard import gearbox_data, health_data, write

DASH = Path(__file__).resolve().parents[1] / "docs" / "dashboard"


def _keys(obj, prefix=""):
    out = set()
    if isinstance(obj, dict):
        for k, v in obj.items():
            out.add(k)
            out |= _keys(v)
    elif isinstance(obj, list) and obj and isinstance(obj[0], dict):
        out |= _keys(obj[0])
    return out


def test_committed_data_has_every_field_the_page_reads():
    data = json.loads((DASH / "data.json").read_text())
    page = (DASH / "index.html").read_text()
    used = set(re.findall(r"\.([a-z]+_[a-z_]+)\b", page))
    missing = {k for k in used if k not in _keys(data)}
    assert not missing, missing
    for key in ("generic", "bathurst"):
        lap = data["laps"][key]
        n = len(lap["s"])
        assert all(len(lap[c]) == n for c in ("x", "y", "z", "t", "v_kmh", "gear", "regen_kn"))


def test_export_is_valid_json(tmp_path):
    out = tmp_path / "d.json"
    data = write(out, health_laps=6)
    again = json.loads(out.read_text())
    assert again["laps"]["bathurst"]["lap_time_s"] == data["laps"]["bathurst"]["lap_time_s"]
    assert len(again["hil"]["faults"]) == 4
    assert len(again["health"]["run_to_failure"]) == 4


def test_gearbox_and_health_sections():
    gb = gearbox_data()
    assert len(gb["pairs"]) == 9 and gb["pairs"][-1]["label"] == "drop"
    hd = health_data(laps=6)
    assert all(len(r["severity"]) == 6 for r in hd["run_to_failure"])
