# Rear brake-by-wire: functional safety concept

This is a portfolio-scale safety concept in the style of ISO 26262 (parts 3 and 4) for the
rear brake-by-wire controller in [`firmware/`](../firmware). It is not a certified work
product. It shows how each safety requirement maps to code and to a test that measures it.

## 1. Item definition

| | |
|---|---|
| Item | Rear axle brake-by-wire (BBW) controller of a hybrid race car |
| Function | Splits the driver's rear braking demand between engine braking, MGU-K regen and the rear friction brake, so the total rear force matches the brake balance target |
| Inputs (CAN) | `0x110` DEMAND: rear target, engine braking estimate, regen limit. `0x111` FEEDBACK: measured caliper force, measured regen force |
| Outputs (CAN) | `0x210` COMMAND: caliper force command, regen force command, controller state |
| Cycle | 1 ms task, all frames every 1 ms |
| Backup | Hydraulic rear brake circuit (driver pedal) when BBW is off. A fixed bias valve gives 85% of the BBW rear target. The powertrain ramps engine braking out when it sees the BBW in SAFE or its commands go stale |
| Out of scope | Front brakes, pedal sensor, the actuators' own diagnostics, the powertrain controller |

## 2. Hazard analysis and risk assessment (HARA)

Ratings use road-car style severity (S), exposure (E) and controllability (C), as if the
same function ran in a road car. A race car has its own rules (FIA technical regulations),
so this is the exercise, not a race-team rating.

| ID | Malfunction | Situation | Hazard | S | E | C | ASIL |
|---|---|---|---|---|---|---|---|
| H1 | Too much rear braking (rear locks before the front) | Hard braking from high speed | Car spins, leaves the road | S3 | E4 | C3 | **D** |
| H2 | Too little rear braking | Hard braking | Longer stop, car runs wide | S2 | E4 | C2 | B |
| H3 | Rear braking when not demanded | Straight at full throttle | Sudden yaw and deceleration | S3 | E4 | C3 | D (covered by H1 mechanisms) |

H1 is the one that phase 5 showed is real: without BBW, a 2026-rules car would put twice
the grip-limited rear force on the axle.

## 3. Safety goals

| ID | Safety goal | ASIL | Safe state | FTTI |
|---|---|---|---|---|
| SG1 | Avoid rear braking force above the balance target by more than 5 pp of total braking | D | BBW off, hydraulic backup only, regen 0, engine braking ramped out | 50 ms |
| SG2 | Avoid a loss of rear braking larger than 25 pp of total braking for longer than 100 ms | B | same | 100 ms |

The FTTI (fault tolerant time interval) of 50 ms comes from the simulation: with stale demand
data the rearward balance error passes 5 pp about 50 to 60 ms after the fault in a 5 g
braking zone (red trace in `docs/figures/hil_faults.png`).

## 4. Functional safety requirements and mechanisms

| ID | Requirement | Mechanism | Code | Test | Measured |
|---|---|---|---|---|---|
| FSR1 | Reject corrupted frames | CRC-8 SAE J1850 over payload and CAN ID low byte | `bbw_e2e_check()` in `firmware/src/bbw_can.c` | `test_e2e_detects_corruption_and_stale_frames` (C), `test_demand_frame_is_bit_exact` | corrupted burst: SAFE after 22 ms |
| FSR2 | Reject repeated or frozen frames | 4-bit alive counter, at most 2 skipped values accepted | `bbw_e2e_check()` | `test_e2e_detects_corruption_and_stale_frames` (C), frozen sender scenario | frozen sender: SAFE after 22 ms |
| FSR3 | Detect loss of input data | Data age per message: DEGRADED after 5 ms, SAFE after 20 ms | `update_state()` in `firmware/src/bbw_ctrl.c` | `test_lost_demand_degrades_then_latches_safe` (C), lost frames scenario | DEGRADED 7 ms, SAFE 22 ms (incl. 2 ms bus latency) |
| FSR4 | Detect an actuator that does not follow its command | First-order model of the caliper (30 ms) against measured force; deviation over 800 N + 25% for 30 ms | `check_caliper()` | `test_stuck_caliper_is_caught` (C), caliper scenario | SAFE after 47 ms |
| FSR5 | In DEGRADED, keep braking from the last good data and stop relying on regen | Regen ramps down at 400 kN/s, caliper covers the rest | `bbw_step()` DEGRADED branch | `test_short_gap_recovers` (C) | rearward error stays 0 pp |
| FSR6 | SAFE is latched until power cycle | No transition out of SAFE | `update_state()` | `test_lost_demand_degrades_then_latches_safe` (C) | |
| FSR7 | Report the state so the powertrain and hydraulics can take over | State in COMMAND byte 6 | `bbw_pack_command()` | `test_command_carries_state` (C) | |
| FSR8 | Powertrain removes engine braking and regen when BBW is SAFE or silent for 10 ms | Engine braking ramp-out, 50 ms | `run_hil()` vehicle side, `src/brakelab/hil.py` | `test_communication_faults_reach_safe_state_in_time` | rearward peak 0.0 pp |

Detection plus reaction (22 ms) is inside the 50 ms FTTI for every communication fault.
The caliper fault (47 ms) is also inside, but with little margin. The README discusses why:
regen trimming partly hides a weak caliper, so the deviation grows slowly.

## 5. Results against the safety goals

From `brakelab hil` (C controller compiled with gcc, run in the loop over a simulated CAN
bus with 1 ms latency each way):

| Fault | SAFE after | Rearward peak, safety on | Rearward peak, safety off | SG1 met? |
|---|---:|---:|---:|---|
| lost demand frames | 22 ms | 0.0 pp | 110 pp | yes |
| corrupted demand frames (100 ms burst) | 22 ms | 0.0 pp | 0.5 pp | yes |
| frozen sender | 22 ms | 0.0 pp | 110 pp | yes |
| caliper loses pressure | 47 ms | 0.0 pp | 0.5 pp | yes |

The trade-off is SG2: in SAFE the hydraulic backup gives 85% of the rear target, so the
balance moves 6 to 7 pp forwards. That is inside SG2's 25 pp, and a forward shift is the
stable direction (the car understeers instead of spinning).

## 6. Software development measures (ISO 26262-6 style)

- C99, no heap, no recursion, fixed 1 ms step, all state in one struct passed by pointer.
- `gcc -std=c99 -Wall -Wextra -Wpedantic -Wconversion -Wshadow ... -Werror`.
- cppcheck with the MISRA C:2012 addon: no findings apart from one documented advisory
  deviation (rule 8.7 for the public API, whose callers are outside the analysed files;
  see `firmware/misra_deviations.txt`). The rule texts are not bundled, so findings show as
  rule numbers.
- clang-tidy `bugprone-*`, `cert-*`, `clang-analyzer-*` as errors.
- Unit tests on the host (`make -C firmware test`) and back-to-back tests against the
  Python reference model (`pytest tests/test_hil.py`), all in CI.

## 7. Known gaps

- Software in the loop on a PC, not yet on a microcontroller. Timing, interrupts and real
  CAN controller behaviour are untested.
- No independent monitoring (no second core or watchdog), which an ASIL D item would need
  (ASIL decomposition, for example D = B(D) + B(D) with a separate monitor).
- The HARA ratings are judgement, not reviewed by a safety team.
