"""Phase 7: the C controller, its CAN codec and the fault-injection loop."""

import ctypes

import numpy as np
import pytest

from brakelab import hil
from brakelab.scenarios_hil import back_to_back, fault_cases


@pytest.fixture(scope="module")
def lib():
    return hil.load_firmware()


def test_python_and_c_crc_agree(lib):
    for payload in (b"123456789", bytes(range(8)), b"\xff" * 7):
        buf = (ctypes.c_uint8 * len(payload))(*payload)
        assert lib.bbw_crc8(buf, len(payload), 0xFF) == hil.crc8(payload)
    assert hil.crc8(b"123456789") ^ 0xFF == 0x4B  # CRC-8 SAE J1850 check value


@pytest.mark.parametrize("target,engine,limit", [(0, 0, 0), (14432.3, 2100.7, 6000), (40000, 0, 1)])
def test_demand_frame_is_bit_exact(lib, target, engine, limit):
    lib.bbw_pack_demand.argtypes = [
        ctypes.POINTER(hil.Demand),
        ctypes.c_uint8,
        ctypes.POINTER(hil.CanFrame),
    ]
    frame = hil.CanFrame()
    lib.bbw_pack_demand(ctypes.byref(hil.Demand(target, engine, limit)), 9, ctypes.byref(frame))
    assert frame.id == hil.ID_DEMAND
    assert bytes(frame.data) == hil.pack_demand(target, engine, limit, 9)
    assert hil.frame_ok(hil.ID_DEMAND, bytes(frame.data))


def test_ecu_waits_for_data_then_commands():
    ecu = hil.Ecu()
    can_id, data = ecu.step()
    assert can_id == hil.ID_COMMAND and ecu.state == 0
    ecu.rx(hil.ID_DEMAND, hil.pack_demand(10000, 2000, 5000, 0))
    ecu.rx(hil.ID_FEEDBACK, hil.pack_feedback(0, 0, 0))
    _, data = ecu.step()
    caliper, regen, state, _ = hil.unpack_command(data)
    assert state == 1
    assert regen == pytest.approx(5000, abs=1)
    assert caliper == pytest.approx(3000, abs=1)


@pytest.fixture(scope="module")
def b2b():
    return back_to_back()


def test_back_to_back_matches_reference(b2b):
    assert max(b2b.max_regen_diff, b2b.max_caliper_diff) < 0.05 * b2b.peak_rear
    assert b2b.c.peak_rearward < 1.0
    assert set(np.unique(b2b.c.state)) <= {0, 1}


@pytest.fixture(scope="module")
def cases():
    return {c.name: c for c in fault_cases()}


@pytest.mark.parametrize("name", ["lost demand frames", "corrupted demand frames", "frozen sender"])
def test_communication_faults_reach_safe_state_in_time(cases, name):
    c = cases[name]
    assert c.degraded_after_ms is not None and c.degraded_after_ms <= 10
    assert c.safe_after_ms is not None and c.safe_after_ms <= 25
    assert c.with_safety.peak_rearward < 1.0


@pytest.mark.parametrize("name", ["lost demand frames", "frozen sender"])
def test_without_safety_stale_data_overbrakes_rear(cases, name):
    assert cases[name].without_safety.peak_rearward > 30
    assert cases[name].without_safety.first_time_in(3) is None


def test_caliper_fault_is_caught_by_plausibility(cases):
    c = cases["caliper loses pressure"]
    assert c.safe_after_ms is not None and c.safe_after_ms <= 60
    assert c.with_safety.mean_error < c.without_safety.mean_error
