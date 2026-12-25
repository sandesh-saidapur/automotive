"""Gearbox health monitoring: features, a load-normalised anomaly detector, a classifier.

Phase 6. Works on ``BenchRun`` data from ``brakelab.bench``.

**Features** (one row per vibration snapshot), the classic gear and bearing indicators:

* ``rms``, ``kurtosis``, ``crest``: overall level and spikiness of the vibration.
* ``mesh``: amplitude of the gear-mesh tone of the engaged gear.
* ``harmonics``: 2nd and 3rd mesh harmonics relative to the first (tooth profile wear).
* ``sidebands``: energy at ``mesh +/- k * shaft`` relative to the mesh tone (a local
  tooth defect modulates the mesh once per revolution).
* ``envelope``: band-pass around the casing resonance, take the envelope, and read the
  envelope spectrum at the bearing defect frequency (the standard bearing test).
* ``floor``: median spectrum level (broadband noise).
* ``oil_residual``: measured oil temperature minus what a healthy thermal twin predicts
  from the logged speed and torque.

Raw features swing with load and speed far more than with early damage, so the detector
first **normalises for operating condition**: on healthy data it fits a linear model of
each feature against speed, torque and gear, and keeps the residuals. Healthy residuals
are close to Gaussian, so the **Mahalanobis distance** of a snapshot's residual vector
from the healthy cloud is a single health index. The alarm threshold is a quantile of
that index on held-out healthy data (a chosen false-alarm rate).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from sklearn.ensemble import IsolationForest, RandomForestClassifier
from sklearn.metrics import confusion_matrix, roc_auc_score

from brakelab.bench import BenchConfig, BenchRun, oil_loss_power, oil_temperature

FEATURES = (
    "rms",
    "kurtosis",
    "crest",
    "mesh",
    "harmonics",
    "sidebands",
    "envelope",
    "floor",
    "oil_residual",
)


def _peak(spec: np.ndarray, freqs: np.ndarray, f: np.ndarray, width: int = 1) -> np.ndarray:
    """Largest bin within +/- ``width`` bins of frequency ``f`` (one per row)."""
    df = freqs[1] - freqs[0]
    k = np.clip(np.rint(f / df).astype(int), width, len(freqs) - width - 1)
    rows = np.arange(spec.shape[0])
    return np.max(np.stack([spec[rows, k + d] for d in range(-width, width + 1)]), axis=0)


def envelope_spectrum(x: np.ndarray, cfg: BenchConfig, f_mesh, f_shaft) -> np.ndarray:
    """Envelope spectrum of each row of ``x`` around the casing resonance.

    Band-pass +/- 2 kHz around the resonance in the frequency domain, with the gear-mesh
    harmonics and their sidebands notched out (they would otherwise beat in the envelope),
    then take the analytic signal's magnitude and its spectrum."""
    x = np.atleast_2d(x)
    n = x.shape[1]
    f_mesh = np.atleast_1d(f_mesh)[:, None]
    f_shaft = np.atleast_1d(f_shaft)[:, None]
    full = np.fft.fft(x, axis=1)
    f = np.abs(np.fft.fftfreq(n, 1 / cfg.fs))[None, :]
    band = np.broadcast_to((f > cfg.resonance_hz - 2000) & (f < cfg.resonance_hz + 2000), x.shape)
    for k in (1, 2, 3):
        band = band & (np.abs(f - k * f_mesh) > 4 * f_shaft)
    pos = np.fft.fftfreq(n, 1 / cfg.fs)[None, :] > 0
    analytic = np.fft.ifft(np.where(band & pos, 2 * full, 0), axis=1)
    env = np.abs(analytic)
    env = env - env.mean(axis=1, keepdims=True)
    win = np.hanning(n)
    return np.abs(np.fft.rfft(env * win, axis=1)) * 2 / win.sum()


def vibration_features(run: BenchRun) -> np.ndarray:
    """The vibration features for every snapshot, shape (snapshots, 8)."""
    cfg = run.config
    x = run.vibration.astype(np.float64)
    n = x.shape[1]
    x = x - x.mean(axis=1, keepdims=True)
    rms = np.sqrt(np.mean(x**2, axis=1))
    kurt = np.mean(x**4, axis=1) / rms**4
    crest = np.max(np.abs(x), axis=1) / rms

    win = np.hanning(n)
    spec = np.abs(np.fft.rfft(x * win, axis=1)) * 2 / win.sum()
    freqs = np.fft.rfftfreq(n, 1 / cfg.fs)
    f_shaft = run.rpm / 60.0
    teeth = np.array(cfg.pinion_teeth)[run.gear - 1]
    f_mesh = teeth * f_shaft
    a1 = _peak(spec, freqs, f_mesh)
    a2 = _peak(spec, freqs, 2 * f_mesh)
    a3 = _peak(spec, freqs, 3 * f_mesh)
    side = sum(_peak(spec, freqs, f_mesh + sgn * k * f_shaft) for k in (1, 2, 3) for sgn in (-1, 1))
    floor = np.median(spec, axis=1)

    env_spec = envelope_spectrum(x, cfg, f_mesh, f_shaft)
    bpfo = cfg.bpfo_order * f_shaft
    env_amp = _peak(env_spec, freqs, bpfo, 2) + _peak(env_spec, freqs, 2 * bpfo, 2)
    env_ref = np.median(env_spec[:, 2:], axis=1)

    eps = 1e-9
    return np.column_stack(
        [
            np.log(rms),
            np.log(kurt),
            np.log(crest),
            np.log(a1 + eps),
            np.log((a2 + a3) / (a1 + eps) + eps),
            np.log(side / (a1 + eps) + eps),
            np.log(env_amp / (env_ref + eps) + eps),
            np.log(floor + eps),
        ]
    )


def oil_residual(run: BenchRun, efficiency: float = 0.975) -> np.ndarray:
    """Measured oil temperature minus the healthy thermal twin's prediction, K."""
    cfg: BenchConfig = run.config
    loss = oil_loss_power(cfg, run.rpm, run.torque, efficiency)
    predicted = oil_temperature(cfg, cfg.hop, loss, t0=run.oil_temp[0])
    return run.oil_temp - predicted


def features(run: BenchRun) -> np.ndarray:
    """All features, shape (snapshots, len(FEATURES))."""
    return np.column_stack([vibration_features(run), oil_residual(run)])


def conditions(run: BenchRun) -> np.ndarray:
    """Operating-condition regressors: speed, torque (with sign and square) and gear."""
    rpm = run.rpm / 10_000
    tq = run.torque / run.config.torque_ref
    gears = np.eye(len(run.config.pinion_teeth))[run.gear - 1]
    return np.column_stack([rpm, rpm**2, tq, tq**2, np.abs(tq), rpm * np.abs(tq), gears])


# ---------------------------------------------------------------------------
# Anomaly detection
# ---------------------------------------------------------------------------


@dataclass
class HealthModel:
    """Load-normalised Mahalanobis anomaly detector trained on healthy data only."""

    false_alarm_rate: float = 0.005
    shrinkage: float = 0.05
    coef: np.ndarray = field(default=None, repr=False)
    mean: np.ndarray = field(default=None, repr=False)
    precision: np.ndarray = field(default=None, repr=False)
    threshold: float = float("nan")

    def residuals(self, feats: np.ndarray, conds: np.ndarray) -> np.ndarray:
        return feats - conds @ self.coef

    def fit(self, train: BenchRun, calibrate: BenchRun) -> HealthModel:
        """Fit the condition model and covariance on ``train``; set the alarm threshold
        so ``false_alarm_rate`` of the independent healthy run ``calibrate`` alarms."""
        f, c = features(train), conditions(train)
        self.coef, *_ = np.linalg.lstsq(c, f, rcond=None)
        r = self.residuals(f, c)
        self.mean = r.mean(axis=0)
        cov = np.cov(r, rowvar=False)
        cov = (1 - self.shrinkage) * cov + self.shrinkage * np.diag(np.diag(cov))
        self.precision = np.linalg.inv(cov)
        self.threshold = float(np.quantile(self.score(calibrate), 1 - self.false_alarm_rate))
        return self

    def score_features(self, feats: np.ndarray, conds: np.ndarray) -> np.ndarray:
        d = self.residuals(feats, conds) - self.mean
        return np.einsum("ij,jk,ik->i", d, self.precision, d)

    def score(self, run: BenchRun) -> np.ndarray:
        """Squared Mahalanobis distance of each snapshot (the health index)."""
        return self.score_features(features(run), conditions(run))

    def contributions(self, run: BenchRun) -> np.ndarray:
        """Each feature's standardised residual (z-score) per snapshot, for diagnosis."""
        d = self.residuals(features(run), conditions(run)) - self.mean
        return d * np.sqrt(np.diag(self.precision))

    def alarms(self, run: BenchRun) -> np.ndarray:
        return self.score(run) > self.threshold


def lap_health(model: HealthModel, run: BenchRun) -> tuple[np.ndarray, np.ndarray]:
    """Per lap: share of snapshots above the alarm threshold, and the median health index."""
    s = model.score(run)
    laps = np.unique(run.lap)
    frac = np.array([np.mean(s[run.lap == k] > model.threshold) for k in laps])
    med = np.array([np.median(s[run.lap == k]) for k in laps])
    return frac, med


def gear_lap_alarms(model: HealthModel, run: BenchRun, min_snapshots: int = 8) -> np.ndarray:
    """Alarm share per lap and gear, shape (laps, gears); nan where a gear is barely used.

    A fault on one gear pair only shows while that gear is engaged, so a lap-wide alarm
    rate dilutes it. Looking gear by gear both finds it sooner and says which gear it is.
    """
    alarms = model.score(run) > model.threshold
    laps = np.unique(run.lap)
    gears = len(run.config.pinion_teeth)
    out = np.full((laps.size, gears), np.nan)
    for i, k in enumerate(laps):
        for g in range(1, gears + 1):
            m = (run.lap == k) & (run.gear == g)
            if m.sum() >= min_snapshots:
                out[i, g - 1] = alarms[m].mean()
    return out


def detection_auc(model: HealthModel, healthy: BenchRun, faulty: BenchRun) -> float:
    """ROC AUC of the health index: healthy snapshots against fault-visible snapshots."""
    sh = model.score(healthy)
    mask = faulty.labels != "healthy"
    sf = model.score(faulty)[mask]
    y = np.r_[np.zeros(sh.size), np.ones(sf.size)]
    return float(roc_auc_score(y, np.r_[sh, sf]))


@dataclass
class RawIsolationForest:
    """Baseline: an isolation forest on the raw features, with no load normalisation."""

    false_alarm_rate: float = 0.005
    forest: IsolationForest = field(default=None, repr=False)
    threshold: float = float("nan")

    def fit(self, train: BenchRun, calibrate: BenchRun, seed: int = 0) -> RawIsolationForest:
        self.forest = IsolationForest(n_estimators=200, random_state=seed).fit(features(train))
        self.threshold = float(np.quantile(self.score(calibrate), 1 - self.false_alarm_rate))
        return self

    def score(self, run: BenchRun) -> np.ndarray:
        return -self.forest.score_samples(features(run))

    def auc(self, healthy: BenchRun, faulty: BenchRun) -> float:
        mask = faulty.labels != "healthy"
        sh, sf = self.score(healthy), self.score(faulty)[mask]
        y = np.r_[np.zeros(sh.size), np.ones(sf.size)]
        return float(roc_auc_score(y, np.r_[sh, sf]))


# ---------------------------------------------------------------------------
# Fault classification
# ---------------------------------------------------------------------------


@dataclass
class FaultClassifier:
    """Random forest on load-normalised residuals (from a fitted ``HealthModel``)."""

    model: HealthModel
    forest: RandomForestClassifier = field(default=None, repr=False)

    def _x(self, run: BenchRun) -> np.ndarray:
        f, c = features(run), conditions(run)
        z = (self.model.residuals(f, c) - self.model.mean) * np.sqrt(np.diag(self.model.precision))
        return np.column_stack([z, c])

    def fit(self, runs: list[BenchRun], seed: int = 0) -> FaultClassifier:
        x = np.vstack([self._x(r) for r in runs])
        y = np.concatenate([r.labels for r in runs])
        self.forest = RandomForestClassifier(
            n_estimators=300, min_samples_leaf=2, random_state=seed, n_jobs=-1
        ).fit(x, y)
        return self

    def predict(self, run: BenchRun) -> np.ndarray:
        return self.forest.predict(self._x(run))

    def confusion(self, runs: list[BenchRun], labels) -> np.ndarray:
        y = np.concatenate([r.labels for r in runs])
        p = np.concatenate([self.predict(r) for r in runs])
        return confusion_matrix(y, p, labels=list(labels))

    def feature_importance(self) -> dict[str, float]:
        names = [*FEATURES, "rpm", "rpm2", "torque", "torque2", "|torque|", "rpm*|torque|"]
        names += [f"gear {g}" for g in range(1, len(self.model.coef) - 5)]
        return dict(zip(names, self.forest.feature_importances_, strict=False))


def snapshot_spectra(run: BenchRun, i: int) -> dict[str, np.ndarray]:
    """Spectrum and envelope spectrum of snapshot ``i``, for plots."""
    cfg = run.config
    x = run.vibration[i].astype(np.float64)
    x = x - x.mean()
    n = x.size
    win = np.hanning(n)
    freqs = np.fft.rfftfreq(n, 1 / cfg.fs)
    spec = np.abs(np.fft.rfft(x * win)) * 2 / win.sum()
    f_shaft = run.rpm[i] / 60
    f_mesh = cfg.pinion_teeth[run.gear[i] - 1] * f_shaft
    env_spec = envelope_spectrum(x, cfg, f_mesh, f_shaft)[0]
    return {
        "freqs": freqs,
        "spectrum": spec,
        "envelope": env_spec,
        "f_shaft": np.array(f_shaft),
        "f_mesh": np.array(f_mesh),
        "bpfo": np.array(cfg.bpfo_order * f_shaft),
    }
