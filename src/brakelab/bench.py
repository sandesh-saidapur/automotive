"""Synthetic gearbox test bench (phase 6).

A transmission test bench spins a gearbox through a duty cycle and logs, among much
else, a vibration accelerometer on the casing and the oil temperature. This module
makes that data from the lap simulator: the bench replays the race car's lap (engine
speed, gear and torque from phase 4) and synthesises what the sensors would see, with
optional faults of a chosen severity.

Vibration model (per short window at constant operating point):

* **Gear mesh.** The engaged gear pair meshes at ``f_mesh = z * f_shaft`` (pinion teeth
  times input shaft frequency). Its first three harmonics have amplitudes that grow
  with transmitted torque.
* **Background.** Broadband noise from everything else on the bench and the sensor.

Faults:

* ``tooth_crack``: a cracked tooth on the 4th-gear pinion. Once per revolution the
  cracked tooth meshes softly, modulating the mesh amplitude. That shows up as
  sidebands at ``f_mesh +/- k f_shaft`` and spiky (high-kurtosis) vibration, but only
  while 4th gear carries load.
* ``wear``: worn tooth profiles on every gear. Higher mesh harmonics, more broadband
  noise, and slightly lower efficiency (so more heat in the oil).
* ``bearing``: an outer-race defect on the input shaft bearing. Each roller hitting the
  defect rings the casing's structural resonance (about 9 kHz), at the ball-pass
  frequency ``BPFO = 4.3 f_shaft``. Invisible in the plain spectrum at low severity, it
  shows in the envelope spectrum.
* ``cooling``: a partly blocked oil cooler. Vibration is unchanged; the oil runs hotter
  than the losses explain.

Oil temperature is a lumped model run continuously through the whole test:
``C dT/dt = P_loss - hA (T - T_ambient)``, ``P_loss = (1 - eta) |P| + windage``.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from brakelab.laptime import RACE_LAP_CAR, LapCar, LapResult
from brakelab.powertrain import RPM

FAULT_KINDS = ("healthy", "tooth_crack", "wear", "bearing", "cooling")
CRACKED_GEAR = 4


@dataclass(frozen=True)
class Fault:
    kind: str = "healthy"
    severity: float = 0.0  # 0 (none) .. 1 (severe, near the end of life)

    def __post_init__(self):
        if self.kind not in FAULT_KINDS:
            raise ValueError(f"unknown fault {self.kind!r}")


HEALTHY = Fault()


@dataclass(frozen=True)
class BenchConfig:
    """Sensor and gearbox parameters for the bench.

    Attributes:
        pinion_teeth: Teeth on the input pinion of each gear pair, 1st gear first.
        bpfo_order: Bearing ball-pass frequency (outer race) per shaft revolution.
        resonance_hz: Casing resonance excited by bearing impacts.
        fs: Accelerometer sample rate, Hz.
        window: Length of each vibration snapshot, s.
        hop: Bench time between snapshots, s.
        torque_ref: Torque that gives the nominal mesh amplitude, N*m.
        noise: Background vibration, g RMS.
        oil_capacity: Heat capacity of oil and casing, J/K.
        cooler_ha: Oil cooler conductance, W/K.
        ambient: Coolant/ambient temperature, deg C.
        windage: Churning losses, W per (rad/s)^2 of input shaft speed.
        oil_noise: Oil temperature sensor noise, K.
    """

    pinion_teeth: tuple[int, ...] = (13, 15, 17, 19, 21, 23, 26, 29)
    bpfo_order: float = 4.3
    resonance_hz: float = 9000.0
    fs: float = 51_200.0
    window: float = 0.04
    hop: float = 0.25
    torque_ref: float = 500.0
    noise: float = 0.3
    oil_capacity: float = 12_000.0
    cooler_ha: float = 220.0
    ambient: float = 40.0
    windage: float = 0.0012
    oil_noise: float = 0.3

    @property
    def n(self) -> int:
        return int(round(self.fs * self.window))


DEFAULT_BENCH = BenchConfig()


@dataclass
class BenchRun:
    """What the bench logged: one row per vibration snapshot."""

    config: BenchConfig
    time: np.ndarray  # s since the start of the test
    lap: np.ndarray  # lap index
    rpm: np.ndarray
    gear: np.ndarray
    torque: np.ndarray  # input torque, N*m (negative = engine braking)
    oil_temp: np.ndarray  # measured, deg C
    vibration: np.ndarray  # (snapshots, samples), g
    faults: list[Fault]  # fault present on each lap

    @property
    def labels(self) -> np.ndarray:
        """Ground truth per snapshot: the fault, if it is active and observable there.

        A cracked 4th-gear tooth only exists in the data while 4th gear is engaged; in
        other gears that snapshot is labelled healthy."""
        out = []
        for lap, gear in zip(self.lap, self.gear, strict=True):
            f = self.faults[lap]
            visible = f.severity > 0 and (f.kind != "tooth_crack" or gear == CRACKED_GEAR)
            out.append(f.kind if visible else "healthy")
        return np.array(out)

    @property
    def severity(self) -> np.ndarray:
        return np.array([self.faults[k].severity for k in self.lap])


def duty_cycle(res: LapResult, lc: LapCar = RACE_LAP_CAR, hop: float = 0.25):
    """Engine speed, gear and input torque sampled every ``hop`` s through the lap."""
    t_lap = res.time
    t = np.arange(0.0, res.lap_time, hop)
    idx = np.clip(np.searchsorted(t_lap, t, side="right") - 1, 0, len(t_lap) - 1)
    rpm = np.maximum(res.rpm[idx], 3000.0)
    gear = res.gear[idx].astype(int)
    eng, mot = lc.car.engine, lc.car.motor
    torque = np.empty_like(t)
    for k, i in enumerate(idx):
        omega = rpm[k] * RPM
        if res.ax[i] > 0.3:  # accelerating: full throttle plus MGU-K
            torque[k] = eng.torque(omega) + mot.torque(omega)
        elif res.ax[i] < -0.5:  # braking: engine drag
            torque[k] = -eng.drag_torque
        else:  # holding speed through a fast corner
            torque[k] = 0.35 * eng.torque(omega)
    return t, rpm, gear, torque


def oil_loss_power(cfg: BenchConfig, rpm, torque, efficiency):
    """Heat into the oil, W."""
    omega = np.asarray(rpm) * RPM
    return (1 - efficiency) * np.abs(np.asarray(torque) * omega) + cfg.windage * omega**2


def oil_temperature(cfg: BenchConfig, dt: float, loss, cooler_scale=1.0, t0=None):
    """Integrate the lumped oil model over a series of loss samples ``dt`` apart."""
    loss = np.asarray(loss, dtype=float)
    scale = np.broadcast_to(np.asarray(cooler_scale, dtype=float), loss.shape)
    temp = np.empty_like(loss)
    t = cfg.ambient + 50.0 if t0 is None else t0
    for i, p in enumerate(loss):
        t += dt * (p - cfg.cooler_ha * scale[i] * (t - cfg.ambient)) / cfg.oil_capacity
        temp[i] = t
    return temp


def _vibration(cfg: BenchConfig, rpm, gear, torque, fault: Fault, rng) -> np.ndarray:
    n = cfg.n
    t = np.arange(n) / cfg.fs
    f_shaft = rpm / 60.0
    z = cfg.pinion_teeth[gear - 1]
    f_mesh = z * f_shaft
    load = 0.3 + abs(torque) / cfg.torque_ref
    sev = fault.severity
    wear = sev if fault.kind == "wear" else 0.0
    harm = np.array([1.0, 0.4 * (1 + 0.3 * wear), 0.15 * (1 + 0.5 * wear)])
    phase0 = rng.uniform(0, 2 * np.pi, 4)
    mesh = sum(harm[k] * np.sin(2 * np.pi * (k + 1) * f_mesh * t + phase0[k]) for k in range(3))
    if fault.kind == "tooth_crack" and gear == CRACKED_GEAR and sev > 0:
        # Once per revolution the cracked tooth is in mesh: a short dip and ring.
        rev_phase = (f_shaft * t + phase0[3] / (2 * np.pi)) % 1.0
        width = 1.0 / z  # one tooth pitch
        pulse = np.exp(-0.5 * ((rev_phase - 0.5) / (0.4 * width)) ** 2)
        mesh = mesh * (1 + 1.6 * sev * pulse) + 1.2 * sev * pulse * np.sin(
            2 * np.pi * cfg.resonance_hz * 0.62 * t
        )
    x = load * mesh
    if fault.kind == "bearing" and sev > 0:
        bpfo = cfg.bpfo_order * f_shaft
        period = 1.0 / bpfo
        start = rng.uniform(0, period)
        impacts = np.arange(start, t[-1], period)
        impacts = impacts + rng.normal(0, 0.01 * period, impacts.size)  # roller slip
        idx = np.clip((impacts * cfg.fs).astype(int), 0, n - 1)
        train = np.zeros(n)
        np.add.at(train, idx, 1.0)
        kt = np.arange(int(0.003 * cfg.fs)) / cfg.fs
        ring = np.exp(-kt / 0.0004) * np.sin(2 * np.pi * cfg.resonance_hz * kt)
        x = x + 1.2 * sev * np.sqrt(load) * np.convolve(train, ring)[:n]
    noise = cfg.noise * (1 + 0.2 * wear)
    return x + rng.normal(0, noise, n)


def run_bench(
    res: LapResult,
    laps: int,
    fault_for_lap: Callable[[int], Fault] | Fault = HEALTHY,
    cfg: BenchConfig = DEFAULT_BENCH,
    lc: LapCar = RACE_LAP_CAR,
    seed: int = 0,
    efficiency: float = 0.975,
) -> BenchRun:
    """Run the bench for ``laps`` laps of the lap's duty cycle with the given fault(s).

    ``fault_for_lap`` is either one fault for the whole test or a function of the lap
    index (for run-to-failure tests where the damage grows).
    """
    rng = np.random.default_rng(seed)
    faults = [fault_for_lap(k) if callable(fault_for_lap) else fault_for_lap for k in range(laps)]
    t1, rpm1, gear1, torque1 = duty_cycle(res, lc, cfg.hop)
    m = len(t1)
    time = np.concatenate([t1 + k * res.lap_time for k in range(laps)])
    lap = np.repeat(np.arange(laps), m)
    rpm = np.tile(rpm1, laps)
    gear = np.tile(gear1, laps)
    torque = np.tile(torque1, laps)
    # Small run-to-run spread in the bench's operating point.
    rpm = rpm * (1 + rng.normal(0, 0.01, rpm.size))
    torque = torque * (1 + rng.normal(0, 0.03, torque.size))

    eff = np.array(
        [efficiency - (0.01 * faults[k].severity if faults[k].kind == "wear" else 0) for k in lap]
    )
    cooler = np.array(
        [1 - 0.5 * faults[k].severity if faults[k].kind == "cooling" else 1.0 for k in lap]
    )
    loss = oil_loss_power(cfg, rpm, torque, eff)
    oil = oil_temperature(cfg, cfg.hop, loss, cooler)
    oil = oil + rng.normal(0, cfg.oil_noise, oil.size)

    vib = np.empty((time.size, cfg.n), dtype=np.float32)
    for i in range(time.size):
        vib[i] = _vibration(cfg, rpm[i], int(gear[i]), torque[i], faults[lap[i]], rng)
    return BenchRun(cfg, time, lap, rpm, gear, torque, oil, vib, faults)
