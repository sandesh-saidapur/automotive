"""Software in the loop: the C brake-by-wire controller drives the simulation over CAN.

Phase 7. The controller in ``firmware/`` is the code that would run on the rear
brake-by-wire ECU. Here it is compiled for the host as a shared library and called with
``ctypes``. It only ever sees 8-byte CAN frames, exactly as it would on a real bus:

* every 1 ms the vehicle (this simulation) sends ``BBW_DEMAND`` (rear target, engine
  braking estimate, regen limit) and ``BBW_FEEDBACK`` (measured caliper and regen force),
* the ECU runs its 1 ms task and answers with ``BBW_COMMAND`` (caliper and regen
  commands, ECU state).

Frames carry a 4-bit alive counter and a CRC-8, both checked on receipt. A virtual bus
in between adds latency and can drop, corrupt or freeze frames, so the safety mechanisms
(timeouts, end-to-end checks, caliper plausibility, safe state with hydraulic backup)
can be exercised with fault injection.

The same frame layout is implemented in Python (``pack_*`` / ``unpack_*``) for the
vehicle side, and tested bit-for-bit against the C code.
"""

from __future__ import annotations

import ctypes
import subprocess
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path

import numpy as np

from brakelab.bbw import RULES_2026, RecoveryRules, _demand, _first_order, regen_force_limit
from brakelab.laptime import RACE_LAP_CAR, LapCar, LapResult

FIRMWARE_DIR = Path(__file__).resolve().parents[2] / "firmware"

ID_DEMAND, ID_FEEDBACK, ID_COMMAND = 0x110, 0x111, 0x210
STATE_NAMES = {0: "INIT", 1: "NORMAL", 2: "DEGRADED", 3: "SAFE"}
FORCE_LSB = 0.5

# ---------------------------------------------------------------------------
# Frame codec (vehicle side), identical layout to firmware/include/bbw_can.h
# ---------------------------------------------------------------------------


def crc8(data: bytes, init: int = 0xFF) -> int:
    """CRC-8 SAE J1850 (polynomial 0x1D), without the final XOR."""
    crc = init
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def force_to_raw(force: float) -> int:
    if not force > 0:
        return 0
    if force >= 32767.5:
        return 0xFFFF
    return int(np.float32(force) / np.float32(FORCE_LSB) + np.float32(0.5))


def _frame(can_id: int, a: float, b: float, c: float, counter: int, upper: int = 0) -> bytes:
    body = bytearray(8)
    for k, v in enumerate((a, b, c)):
        raw = force_to_raw(v)
        body[2 * k] = raw & 0xFF
        body[2 * k + 1] = raw >> 8
    body[6] = (counter & 0x0F) | ((upper & 0x0F) << 4)
    body[7] = crc8(bytes([can_id & 0xFF]), crc8(bytes(body[:7]))) ^ 0xFF
    return bytes(body)


def pack_demand(target: float, engine: float, regen_limit: float, counter: int) -> bytes:
    return _frame(ID_DEMAND, target, engine, regen_limit, counter)


def pack_feedback(caliper: float, regen: float, counter: int) -> bytes:
    return _frame(ID_FEEDBACK, caliper, regen, 0.0, counter)


def frame_ok(can_id: int, data: bytes) -> bool:
    return crc8(bytes([can_id & 0xFF]), crc8(data[:7])) ^ 0xFF == data[7]


def unpack_command(data: bytes) -> tuple[float, float, int, int]:
    """Caliper command (N), regen command (N), ECU state, alive counter."""
    cal = (data[0] | data[1] << 8) * FORCE_LSB
    reg = (data[2] | data[3] << 8) * FORCE_LSB
    return cal, reg, data[6] >> 4, data[6] & 0x0F


# ---------------------------------------------------------------------------
# ctypes binding to the C controller
# ---------------------------------------------------------------------------


class CanFrame(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint16), ("data", ctypes.c_uint8 * 8)]


class Demand(ctypes.Structure):
    _fields_ = [
        (n, ctypes.c_float) for n in ("rear_target_n", "engine_estimate_n", "regen_limit_n")
    ]


class Feedback(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("caliper_measured_n", "regen_measured_n")]


class Config(ctypes.Structure):
    _fields_ = [
        ("dt_s", ctypes.c_float),
        ("degraded_after_ms", ctypes.c_uint16),
        ("safe_after_ms", ctypes.c_uint16),
        ("regen_ramp_n_per_s", ctypes.c_float),
        ("caliper_tau_s", ctypes.c_float),
        ("plaus_abs_n", ctypes.c_float),
        ("plaus_rel", ctypes.c_float),
        ("plaus_after_ms", ctypes.c_uint16),
        ("max_counter_skip", ctypes.c_uint8),
        ("safety_enabled", ctypes.c_uint8),
    ]


class Ctrl(ctypes.Structure):
    _fields_ = [
        ("state", ctypes.c_int),
        ("demand", Demand),
        ("feedback", Feedback),
        ("demand_age_ms", ctypes.c_uint16),
        ("feedback_age_ms", ctypes.c_uint16),
        ("demand_counter", ctypes.c_uint8),
        ("feedback_counter", ctypes.c_uint8),
        ("tx_counter", ctypes.c_uint8),
        ("have_demand", ctypes.c_uint8),
        ("have_feedback", ctypes.c_uint8),
        ("caliper_cmd_n", ctypes.c_float),
        ("regen_cmd_n", ctypes.c_float),
        ("caliper_model_n", ctypes.c_float),
        ("plaus_ms", ctypes.c_uint16),
        ("faults", ctypes.c_uint8),
        ("e2e_errors", ctypes.c_uint16),
    ]


@cache
def load_firmware(build: bool = True) -> ctypes.CDLL:
    """Build (``make lib``) if needed and load the controller library."""
    lib_path = FIRMWARE_DIR / "build" / "libbbw.so"
    if build:
        subprocess.run(["make", "-s", "lib"], cwd=FIRMWARE_DIR, check=True)
    lib = ctypes.CDLL(str(lib_path))
    for name in ("bbw_sizeof_ctrl", "bbw_sizeof_config", "bbw_sizeof_frame"):
        getattr(lib, name).restype = ctypes.c_size_t
    sizes = {
        "ctrl": (lib.bbw_sizeof_ctrl(), ctypes.sizeof(Ctrl)),
        "config": (lib.bbw_sizeof_config(), ctypes.sizeof(Config)),
        "frame": (lib.bbw_sizeof_frame(), ctypes.sizeof(CanFrame)),
    }
    bad = {k: v for k, v in sizes.items() if v[0] != v[1]}
    if bad:
        raise RuntimeError(f"ctypes struct layout does not match the C code: {bad}")
    lib.bbw_step.argtypes = [ctypes.POINTER(Ctrl), ctypes.POINTER(Config), ctypes.POINTER(CanFrame)]
    lib.bbw_rx.argtypes = [ctypes.POINTER(Ctrl), ctypes.POINTER(Config), ctypes.POINTER(CanFrame)]
    lib.bbw_init.argtypes = [ctypes.POINTER(Ctrl)]
    lib.bbw_default_config.argtypes = [ctypes.POINTER(Config)]
    lib.bbw_crc8.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint8, ctypes.c_uint8]
    lib.bbw_crc8.restype = ctypes.c_uint8
    return lib


class Ecu:
    """The C controller, fed and read through CAN frames only."""

    def __init__(self, safety: bool = True, lib: ctypes.CDLL | None = None):
        self.lib = lib or load_firmware()
        self.cfg = Config()
        self.lib.bbw_default_config(ctypes.byref(self.cfg))
        self.cfg.safety_enabled = 1 if safety else 0
        self.ctrl = Ctrl()
        self.lib.bbw_init(ctypes.byref(self.ctrl))

    def rx(self, can_id: int, data: bytes) -> None:
        f = CanFrame(can_id, (ctypes.c_uint8 * 8)(*data))
        self.lib.bbw_rx(ctypes.byref(self.ctrl), ctypes.byref(self.cfg), ctypes.byref(f))

    def step(self) -> tuple[int, bytes]:
        f = CanFrame()
        self.lib.bbw_step(ctypes.byref(self.ctrl), ctypes.byref(self.cfg), ctypes.byref(f))
        return f.id, bytes(f.data)

    @property
    def state(self) -> int:
        return int(self.ctrl.state)

    @property
    def faults(self) -> int:
        return int(self.ctrl.faults)


# ---------------------------------------------------------------------------
# Virtual CAN bus with fault injection
# ---------------------------------------------------------------------------

# A fault injector gets (time_s, can_id, data) and returns the data to deliver, or None
# to drop the frame.
Injector = Callable[[float, int, bytes], bytes | None]


def drop_frames(can_id: int, start: float, end: float) -> Injector:
    """Lose every frame with this ID in [start, end) (wiring fault, bus-off)."""
    return lambda t, i, d: None if (i == can_id and start <= t < end) else d


def corrupt_frames(can_id: int, start: float, end: float) -> Injector:
    """Flip a high bit of the first signal (EMI): +/- 4 kN on the rear target.

    The CRC no longer matches, so an ECU that checks it rejects the frame."""

    def inj(t, i, d):
        if i == can_id and start <= t < end:
            return d[:1] + bytes([d[1] ^ 0x20]) + d[2:]
        return d

    return inj


def freeze_frames(can_id: int, start: float) -> Injector:
    """From ``start`` on, the sender repeats its last frame (hung software)."""
    held: dict[str, bytes] = {}

    def inj(t, i, d):
        if i != can_id:
            return d
        if t < start:
            held["last"] = d
            return d
        return held.get("last", d)

    return inj


@dataclass
class VirtualBus:
    latency_ms: int = 1
    injectors: list[Injector] = field(default_factory=list)
    _queue: list[tuple[int, int, bytes]] = field(default_factory=list)

    def send(self, tick: int, t: float, can_id: int, data: bytes) -> None:
        for inj in self.injectors:
            data = inj(t, can_id, data)
            if data is None:
                return
        self._queue.append((tick + self.latency_ms, can_id, data))

    def receive(self, tick: int, ids: set[int]) -> list[tuple[int, bytes]]:
        out = [(i, d) for (due, i, d) in self._queue if due <= tick and i in ids]
        self._queue = [q for q in self._queue if not (q[0] <= tick and q[1] in ids)]
        return out


# ---------------------------------------------------------------------------
# Closed loop: plant + bus + ECU
# ---------------------------------------------------------------------------


@dataclass
class HilResult:
    label: str
    t: np.ndarray
    total: np.ndarray
    rear_target: np.ndarray
    engine: np.ndarray
    regen: np.ndarray
    caliper: np.ndarray
    state: np.ndarray  # ECU state reported on the bus (per ms)
    backup: np.ndarray  # vehicle on hydraulic backup
    fault_window: tuple[float, float] | None

    @property
    def rear_actual(self) -> np.ndarray:
        return self.engine + self.regen + self.caliper

    @property
    def balance_error(self) -> np.ndarray:
        """Rearward balance shift, percentage points, under hard braking (else 0)."""
        active = self.total > 0.3 * self.total.max()
        with np.errstate(invalid="ignore", divide="ignore"):
            err = (self.rear_actual - self.rear_target) / self.total * 100
        return np.where(active, err, 0.0)

    def _after_fault(self) -> np.ndarray:
        start = self.fault_window[0] if self.fault_window else 0.0
        return self.balance_error[self.t >= start]

    @property
    def peak_rearward(self) -> float:
        """Largest rearward balance shift after the fault starts (rear over-braked:
        risk of a spin), pp."""
        return float(max(self._after_fault().max(), 0.0))

    @property
    def peak_forward(self) -> float:
        """Largest forward balance shift after the fault starts (rear under-braked:
        longer stops, but the car stays stable), pp."""
        return float(max(-self._after_fault().min(), 0.0))

    @property
    def mean_error(self) -> float:
        """Mean absolute balance error under hard braking after the fault starts, pp."""
        active = self.total > 0.3 * self.total.max()
        start = self.fault_window[0] if self.fault_window else 0.0
        sel = active & (self.t >= start)
        return float(np.mean(np.abs(self.balance_error[sel]))) if sel.any() else 0.0

    def first_time_in(self, state: int) -> float | None:
        idx = np.flatnonzero(self.state == state)
        return None if idx.size == 0 else float(self.t[idx[0]])


def run_hil(
    res: LapResult,
    window,
    label: str = "nominal",
    injectors: list[Injector] | None = None,
    fault_window: tuple[float, float] | None = None,
    safety: bool = True,
    caliper_fault_at: float | None = None,
    lc: LapCar = RACE_LAP_CAR,
    rules: RecoveryRules = RULES_2026,
    balance: float = 0.58,
    caliper_tau: float = 0.030,
    motor_tau: float = 0.004,
    engine_tau: float = 0.010,
    pedal_tau: float = 0.040,
    backup_share: float = 0.85,
    command_timeout_ms: int = 10,
    engine_cut_tau: float = 0.050,
) -> HilResult:
    """Run one braking zone with the C controller in the loop, at 1 ms.

    ``fault_window`` times are relative to the start of the braking zone. With
    ``caliper_fault_at`` the brake-by-wire caliper loses pressure at that time (it
    delivers nothing), which only the ECU's plausibility check can catch.

    Backup mode (ECU in SAFE, or its commands lost for ``command_timeout_ms``): the rear
    caliper is driven by the hydraulic circuit at ``backup_share`` of the rear target,
    the inverter drops regen, and the engine controller winds engine braking out (it can
    no longer be compensated), so the rear errs towards under-braking, the safe side.
    """
    dt = 0.001
    t_lap = res.time[window]
    t = np.arange(t_lap[0], t_lap[-1], dt)
    v = np.interp(t, t_lap, res.v[window])
    gear = res.gear[window][np.searchsorted(t_lap, t, side="right") - 1]
    _, total_lap, _ = _demand(res, lc)
    total = _first_order(np.interp(t, t_lap, total_lap[window]), pedal_tau, dt)
    target = (1 - balance) * total
    eng_static = np.minimum(np.interp(t, t_lap, res.engine_brake[window]), target)
    g_lim = np.array(
        [regen_force_limit(lc, rules, vi, int(g)) for vi, g in zip(v, gear, strict=True)]
    )
    tz = t - t[0]

    ecu = Ecu(safety=safety)
    bus = VirtualBus(injectors=list(injectors or []))
    a_cal = dt / (caliper_tau + dt)
    a_mot = dt / (motor_tau + dt)
    a_eng = dt / (engine_tau + dt)
    a_cut = dt / (engine_cut_tau + dt)
    caliper = regen = eng = 0.0
    cal_cmd = reg_cmd = 0.0
    ecu_state = 0
    last_cmd_tick = -10_000
    last_cmd_ctr: int | None = None
    n = t.size
    out_cal, out_reg, out_eng = np.empty(n), np.empty(n), np.empty(n)
    out_state, out_backup = np.empty(n, dtype=int), np.zeros(n, dtype=bool)
    for k in range(n):
        # Vehicle -> ECU
        ctr = k & 0x0F
        bus.send(k, tz[k], ID_DEMAND, pack_demand(target[k], eng_static[k], g_lim[k], ctr))
        bus.send(k, tz[k], ID_FEEDBACK, pack_feedback(caliper, regen, ctr))
        for can_id, data in bus.receive(k, {ID_DEMAND, ID_FEEDBACK}):
            ecu.rx(can_id, data)
        can_id, data = ecu.step()
        bus.send(k, tz[k], can_id, data)
        # ECU -> vehicle: accept commands that pass the vehicle's own E2E check.
        for can_id, data in bus.receive(k, {ID_COMMAND}):
            c_cal, c_reg, st, cctr = unpack_command(data)
            if frame_ok(can_id, data) and cctr != last_cmd_ctr:
                cal_cmd, reg_cmd, ecu_state, last_cmd_ctr = c_cal, c_reg, st, cctr
                last_cmd_tick = k
        stale = (k - last_cmd_tick) > command_timeout_ms
        backup = ecu_state == 3 or (stale and k > command_timeout_ms)
        # Actuators
        if backup:
            cal_target = backup_share * target[k]  # hydraulic rear circuit
            reg_target = 0.0  # inverter drops regen when the ECU is lost or safe
        else:
            cal_target = cal_cmd
            reg_target = min(reg_cmd, g_lim[k])
        if caliper_fault_at is not None and tz[k] >= caliper_fault_at and not backup:
            cal_target = 0.0  # BBW caliper lost pressure
        caliper += a_cal * (cal_target - caliper)
        regen += a_mot * (reg_target - regen)
        eng += (a_cut * (0.0 - eng)) if backup else (a_eng * (eng_static[k] - eng))
        out_cal[k], out_reg[k], out_eng[k] = caliper, regen, eng
        out_state[k], out_backup[k] = ecu_state, backup
    return HilResult(
        label, tz, total, target, out_eng, out_reg, out_cal, out_state, out_backup, fault_window
    )
