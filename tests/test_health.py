"""Phase 6: synthetic bench data, features, anomaly detection and classification."""

import numpy as np
import pytest

from brakelab.bench import CRACKED_GEAR, Fault, run_bench
from brakelab.health import (
    FEATURES,
    FaultClassifier,
    HealthModel,
    detection_auc,
    features,
    gear_lap_alarms,
)
from brakelab.laptime import RACE_LAP_CAR, simulate_lap


@pytest.fixture(scope="module")
def lap():
    return simulate_lap(RACE_LAP_CAR)


@pytest.fixture(scope="module")
def model(lap):
    return HealthModel().fit(run_bench(lap, 4, seed=1), run_bench(lap, 2, seed=2))


@pytest.fixture(scope="module")
def healthy(lap):
    return run_bench(lap, 2, seed=3)


def test_unknown_fault_is_rejected():
    with pytest.raises(ValueError):
        Fault("flat_tyre", 0.5)


def test_bench_data_shapes_and_oil_temperature(lap, healthy):
    n = healthy.time.size
    assert healthy.vibration.shape == (n, healthy.config.n)
    assert set(np.unique(healthy.gear)) <= set(range(1, 9))
    assert 80 < healthy.oil_temp.mean() < 140  # a warm, healthy gearbox
    hot = run_bench(lap, 2, Fault("cooling", 0.8), seed=3)
    assert hot.oil_temp[-50:].mean() > healthy.oil_temp[-50:].mean() + 20


def test_crack_is_only_visible_in_its_gear(lap):
    run = run_bench(lap, 1, Fault("tooth_crack", 0.8), seed=4)
    labels = run.labels
    assert np.all(labels[run.gear == CRACKED_GEAR] == "tooth_crack")
    assert np.all(labels[run.gear != CRACKED_GEAR] == "healthy")


def test_features_respond_to_their_faults(lap, model, healthy):
    idx = {name: k for k, name in enumerate(FEATURES)}
    f0 = features(healthy)
    crack = run_bench(lap, 2, Fault("tooth_crack", 0.8), seed=3)
    bearing = run_bench(lap, 2, Fault("bearing", 0.8), seed=3)
    g4 = crack.gear == CRACKED_GEAR
    assert features(crack)[g4, idx["sidebands"]].mean() > f0[g4, idx["sidebands"]].mean() + 0.5
    # After load normalisation the bearing defect stands out in the envelope feature.
    z = model.contributions(bearing)[:, idx["envelope"]]
    z0 = model.contributions(healthy)[:, idx["envelope"]]
    assert np.median(z) > np.median(z0) + 2


def test_false_alarm_rate_is_near_target(model, healthy):
    assert model.alarms(healthy).mean() < 0.02


def test_detection_improves_with_severity(lap, model, healthy):
    for kind in ("bearing", "wear", "cooling"):
        weak = detection_auc(model, healthy, run_bench(lap, 2, Fault(kind, 0.1), seed=20))
        strong = detection_auc(model, healthy, run_bench(lap, 2, Fault(kind, 0.8), seed=21))
        assert strong > 0.97
        assert strong >= weak


def test_crack_alarms_concentrate_in_fourth_gear(lap, model):
    run = run_bench(lap, 2, Fault("tooth_crack", 0.8), seed=30)
    by_gear = np.nan_to_num(gear_lap_alarms(model, run))
    assert int(np.argmax(by_gear.mean(axis=0))) + 1 == CRACKED_GEAR


def test_classifier_beats_chance_on_unseen_severity(lap, model):
    train = [run_bench(lap, 1, seed=40)] + [
        run_bench(lap, 1, Fault(k, 0.8), seed=41 + i)
        for i, k in enumerate(("wear", "bearing", "cooling"))
    ]
    test = [run_bench(lap, 1, seed=50)] + [
        run_bench(lap, 1, Fault(k, 0.5), seed=51 + i)
        for i, k in enumerate(("wear", "bearing", "cooling"))
    ]
    clf = FaultClassifier(model).fit(train)
    labels = ("healthy", "wear", "bearing", "cooling")
    cm = clf.confusion(test, labels)
    assert np.trace(cm) / cm.sum() > 0.8
