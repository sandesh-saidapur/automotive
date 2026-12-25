"""Phase 8: gearbox layout design."""

import pytest

from brakelab.gearbox_design import (
    RACE_GEAR_STEEL,
    ROAD_GEAR_STEEL,
    DesignRules,
    GearPair,
    best_teeth,
    design_gearbox_layout,
    export_dxf,
    lewis_form_factor,
    peak_input_torque,
    required_face,
)
from brakelab.powertrain import (
    NO_MOTOR,
    RACE_ENGINE,
    RACE_GEARBOX,
    RACE_MGUK,
    ROAD_ENGINE,
    ROAD_GEARBOX,
)


@pytest.fixture(scope="module")
def race():
    return design_gearbox_layout(RACE_GEARBOX, RACE_ENGINE, RACE_MGUK)


def test_lewis_factor_grows_with_teeth():
    assert lewis_form_factor(12) == pytest.approx(0.245)
    assert lewis_form_factor(20) == pytest.approx(0.322)
    assert lewis_form_factor(14) < lewis_form_factor(30) < lewis_form_factor(100)


def test_best_teeth_hits_ratio_and_sum():
    z1, z2 = best_teeth(2.0, 60, 14)
    assert (z1, z2) == (20, 40)
    z1, z2 = best_teeth(3.64, 65, 14)
    assert abs(z1 + z2 - 65) <= 1 and z1 >= 14
    assert z2 / z1 == pytest.approx(3.64, rel=0.02)


def test_required_face_meets_both_limits():
    rules = DesignRules()
    b = required_face(20, 40, 3.0, 600.0, rules, RACE_GEAR_STEEL)
    p = GearPair("x", 20, 40, 2.0, 3.0, b, 600.0)
    assert p.bending_stress(rules) <= RACE_GEAR_STEEL.bending_limit * 1.0001
    assert p.contact_stress(rules, RACE_GEAR_STEEL) <= RACE_GEAR_STEEL.contact_limit * 1.0001
    # Twice the torque needs a wider gear.
    assert required_face(20, 40, 3.0, 1200.0, rules, RACE_GEAR_STEEL) > b


def test_peak_input_torque_adds_engine_and_motor():
    t = peak_input_torque(RACE_ENGINE, RACE_MGUK)
    assert 370 < t <= 370 + 500
    assert peak_input_torque(ROAD_ENGINE, NO_MOTOR) == pytest.approx(350, abs=1)


def test_race_design_is_consistent(race):
    rules = race.rules
    assert len(race.pairs) == 8
    assert race.max_ratio_error <= rules.ratio_tolerance
    for p in race.pairs:
        # One centre distance for all pairs, within one tooth of profile shift.
        assert abs(p.z_driver + p.z_driven - race.tooth_sum) <= 1
        assert min(p.z_driver, p.z_driven) >= rules.min_teeth
        assert rules.min_face <= p.face <= rules.max_face
        assert p.bending_stress(rules) <= race.material.bending_limit * 1.0001
        assert p.contact_stress(rules, race.material) <= race.material.contact_limit * 1.0001
    # Lower gears carry more tooth load per unit face, so they are wider.
    faces = [p.face for p in race.pairs]
    assert faces == sorted(faces, reverse=True)
    assert race.final_ratio == pytest.approx(race.final_target, rel=0.01)
    assert 3.0 <= race.bevel_crown / race.bevel_pinion <= 4.0


def test_road_design_with_overdrive_gears():
    d = design_gearbox_layout(ROAD_GEARBOX, ROAD_ENGINE, NO_MOTOR, ROAD_GEAR_STEEL)
    assert d.max_ratio_error <= d.rules.ratio_tolerance
    assert d.pairs[-1].ratio < 1.0  # overdrive: driver bigger than driven


def test_stronger_steel_gives_a_smaller_gearbox():
    weak = design_gearbox_layout(
        RACE_GEARBOX, RACE_ENGINE, RACE_MGUK, ROAD_GEAR_STEEL, DesignRules(max_face=40.0)
    )
    strong = design_gearbox_layout(
        RACE_GEARBOX, RACE_ENGINE, RACE_MGUK, RACE_GEAR_STEEL, DesignRules(max_face=40.0)
    )
    assert strong.centre_distance < weak.centre_distance


def test_dxf_export(race, tmp_path):
    path = tmp_path / "g.dxf"
    export_dxf(race, path)
    text = path.read_text()
    assert text.startswith("0\nSECTION") and text.rstrip().endswith("EOF")
    assert text.count("POLYLINE") == 2 * (len(race.pairs) + 1)
    assert "GEAR1" in text and "DROP" in text
