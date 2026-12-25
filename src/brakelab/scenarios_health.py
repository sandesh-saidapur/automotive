"""Phase 6 scenarios: detection against severity, fault classification, run-to-failure."""

from __future__ import annotations

import warnings
from dataclasses import dataclass

import numpy as np

from brakelab.bench import FAULT_KINDS, Fault, run_bench
from brakelab.health import (
    FaultClassifier,
    HealthModel,
    RawIsolationForest,
    detection_auc,
    gear_lap_alarms,
    lap_health,
)
from brakelab.laptime import RACE_LAP_CAR, LapResult, simulate_lap

FAULTS = FAULT_KINDS[1:]


@dataclass
class Trained:
    lap: LapResult
    model: HealthModel
    baseline: RawIsolationForest
    healthy_test: object  # BenchRun


def train_detector(laps_train: int = 8, laps_cal: int = 4, laps_test: int = 4) -> Trained:
    """Train on healthy bench data only, calibrate the threshold on a second healthy run."""
    lap = simulate_lap(RACE_LAP_CAR)
    train = run_bench(lap, laps_train, seed=1)
    cal = run_bench(lap, laps_cal, seed=2)
    test = run_bench(lap, laps_test, seed=3)
    return Trained(lap, HealthModel().fit(train, cal), RawIsolationForest().fit(train, cal), test)


@dataclass
class SeverityPoint:
    fault: str
    severity: float
    detection_rate: float  # share of fault-visible snapshots above the threshold
    auc: float
    baseline_auc: float


def severity_sweep(tr: Trained, severities=(0.1, 0.2, 0.3, 0.5, 0.8), laps: int = 3):
    out = []
    for k, kind in enumerate(FAULTS):
        for j, sev in enumerate(severities):
            run = run_bench(tr.lap, laps, Fault(kind, sev), seed=100 + 10 * k + j)
            visible = run.labels != "healthy"
            out.append(
                SeverityPoint(
                    kind,
                    sev,
                    float(tr.model.alarms(run)[visible].mean()),
                    detection_auc(tr.model, tr.healthy_test, run),
                    tr.baseline.auc(tr.healthy_test, run),
                )
            )
    return out


@dataclass
class ClassifierResult:
    labels: tuple[str, ...]
    confusion: np.ndarray  # rows = truth, columns = predicted
    accuracy: float
    importance: dict[str, float]

    @property
    def recall(self) -> dict[str, float]:
        return {
            lab: float(self.confusion[i, i] / max(self.confusion[i].sum(), 1))
            for i, lab in enumerate(self.labels)
        }


def classify(tr: Trained, train_sev=(0.4, 0.8), test_sev=(0.3, 0.6), laps: int = 2):
    """Train a fault classifier on two severities and test it on two others (new seeds)."""
    train_runs = [run_bench(tr.lap, laps, seed=500)]
    test_runs = [run_bench(tr.lap, laps, seed=600)]
    for k, kind in enumerate(FAULTS):
        for j, sev in enumerate(train_sev):
            train_runs.append(run_bench(tr.lap, laps, Fault(kind, sev), seed=510 + 10 * k + j))
        for j, sev in enumerate(test_sev):
            test_runs.append(run_bench(tr.lap, laps, Fault(kind, sev), seed=610 + 10 * k + j))
    clf = FaultClassifier(tr.model).fit(train_runs)
    cm = clf.confusion(test_runs, FAULT_KINDS)
    return ClassifierResult(
        FAULT_KINDS, cm, float(np.trace(cm) / cm.sum()), clf.feature_importance()
    )


@dataclass
class RunToFailure:
    fault: str
    severity: np.ndarray  # per lap
    alarm_fraction: np.ndarray  # per lap, all gears
    gear_alarms: np.ndarray  # per lap and gear
    detected_lap: int | None  # first of two consecutive laps with a gear over threshold
    detected_gear: int | None  # the gear the alarms concentrate in, if they do
    lap_threshold: float

    @property
    def detected_severity(self) -> float | None:
        return None if self.detected_lap is None else float(self.severity[self.detected_lap])

    @property
    def worst_gear_alarms(self) -> np.ndarray:
        return np.nanmax(self.gear_alarms, axis=1)


def run_to_failure(
    tr: Trained, kind: str = "bearing", laps: int = 30, lap_threshold: float = 0.15, seed=900
) -> RunToFailure:
    """Damage grows with the square of time (slow start, fast end) from 0 to 1.

    Alarm rule: some gear has more than ``lap_threshold`` of its snapshots over the
    detector threshold on two laps in a row."""

    def fault(k: int) -> Fault:
        return Fault(kind, (k / (laps - 1)) ** 2)

    run = run_bench(tr.lap, laps, fault, seed=seed)
    frac, _ = lap_health(tr.model, run)
    by_gear = gear_lap_alarms(tr.model, run)
    over = np.nanmax(by_gear, axis=1) > lap_threshold
    detected = next((k for k in range(laps - 1) if over[k] and over[k + 1]), None)
    gear = None
    if detected is not None:
        # Name a gear only if the alarms really concentrate there (a local defect);
        # wear or a cooling fault light up every gear.
        with np.errstate(all="ignore"), warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)  # gears never used: all-nan
            row = np.nanmean(by_gear[detected : detected + 4], axis=0)
        row = np.nan_to_num(row)
        top = int(np.nanargmax(row))
        others = np.delete(row, top)
        if row[top] > 0.15 and row[top] > 3 * max(np.nanmedian(others), 0.02):
            gear = top + 1
    sev = np.array([fault(k).severity for k in range(laps)])
    return RunToFailure(kind, sev, frac, by_gear, detected, gear, lap_threshold)
