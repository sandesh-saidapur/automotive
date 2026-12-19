import pytest

from brakelab.tyre import DRY_ASPHALT, ICE, SURFACES, WET_ASPHALT


def test_free_rolling_has_no_force():
    for tyre in SURFACES.values():
        assert tyre.friction(0.0) == pytest.approx(0.0)


@pytest.mark.parametrize("tyre", SURFACES.values(), ids=SURFACES.keys())
def test_peak_matches_d_and_beats_locked(tyre):
    slip, mu = tyre.peak()
    assert mu == pytest.approx(tyre.d, rel=1e-3)
    assert 0.05 < slip < 0.5
    assert tyre.locked_mu < mu


def test_surface_ordering():
    assert DRY_ASPHALT.peak()[1] > WET_ASPHALT.peak()[1] > ICE.peak()[1]


def test_force_scales_with_load():
    assert DRY_ASPHALT.force(0.1, 2000) == pytest.approx(2 * DRY_ASPHALT.force(0.1, 1000))
