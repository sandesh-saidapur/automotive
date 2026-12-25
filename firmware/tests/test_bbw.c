/* Unit tests for the brake-by-wire CAN codec and controller. */
#include <math.h>
#include <string.h>

#include "bbw_can.h"
#include "bbw_ctrl.h"
#include "minitest.h"

/* ---------------------------------------------------------------- CAN codec */

static void test_crc8_matches_sae_j1850_check_value(void)
{
    const uint8_t msg[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK((uint8_t)(bbw_crc8(msg, 9U, 0xFFU) ^ 0xFFU) == 0x4BU);
}

static void test_force_scaling_rounds_and_saturates(void)
{
    CHECK(bbw_force_to_raw(0.0F) == 0U);
    CHECK(bbw_force_to_raw(-50.0F) == 0U);
    CHECK(bbw_force_to_raw(NAN) == 0U);
    CHECK(bbw_force_to_raw(1000.2F) == 2000U);
    CHECK(bbw_force_to_raw(1000.3F) == 2001U);
    CHECK(bbw_force_to_raw(1.0e9F) == 0xFFFFU);
    CHECK_NEAR(bbw_raw_to_force(2001U), 1000.5F, 1e-3F);
}

static void test_demand_round_trip(void)
{
    bbw_demand_t in = {12345.5F, 1500.0F, 4000.0F};
    bbw_demand_t out;
    bbw_can_frame_t f;
    uint8_t ctr = 0xFFU;
    bbw_pack_demand(&in, 7U, &f);
    CHECK(f.id == BBW_CAN_ID_DEMAND);
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_DEMAND, &ctr, 1U) == BBW_E2E_OK);
    CHECK(ctr == 7U);
    bbw_unpack_demand(&f, &out);
    CHECK_NEAR(out.rear_target_n, 12345.5F, 0.25F);
    CHECK_NEAR(out.engine_estimate_n, 1500.0F, 0.25F);
    CHECK_NEAR(out.regen_limit_n, 4000.0F, 0.25F);
}

static void test_command_carries_state(void)
{
    bbw_command_t in = {2000.0F, 3000.0F, (uint8_t)BBW_STATE_DEGRADED};
    bbw_command_t out;
    bbw_can_frame_t f;
    bbw_pack_command(&in, 3U, &f);
    bbw_unpack_command(&f, &out);
    CHECK(out.state == (uint8_t)BBW_STATE_DEGRADED);
    CHECK_NEAR(out.regen_cmd_n, 3000.0F, 0.25F);
}

static void test_e2e_detects_corruption_and_stale_frames(void)
{
    bbw_feedback_t sig = {500.0F, 0.0F};
    bbw_can_frame_t f;
    uint8_t ctr = 0xFFU;
    bbw_pack_feedback(&sig, 14U, &f);
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_FEEDBACK, &ctr, 1U) == BBW_E2E_OK);
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_FEEDBACK, &ctr, 1U) == BBW_E2E_REPEATED);
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_DEMAND, &ctr, 1U) == BBW_E2E_BAD_ID);
    bbw_pack_feedback(&sig, 15U, &f);
    f.data[1] ^= 0x10U; /* one flipped bit */
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_FEEDBACK, &ctr, 1U) == BBW_E2E_BAD_CRC);
    bbw_pack_feedback(&sig, 0U, &f); /* 14 -> 0 wraps: one frame lost, tolerated */
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_FEEDBACK, &ctr, 1U) == BBW_E2E_OK);
    bbw_pack_feedback(&sig, 5U, &f); /* four lost */
    CHECK(bbw_e2e_check(&f, BBW_CAN_ID_FEEDBACK, &ctr, 1U) == BBW_E2E_SKIPPED);
    CHECK(ctr == 5U); /* resynchronised */
}

/* --------------------------------------------------------------- controller */

typedef struct {
    bbw_ctrl_t ctrl;
    bbw_config_t cfg;
    uint8_t demand_ctr;
    uint8_t feedback_ctr;
    bbw_command_t last;
} rig_t;

static void rig_init(rig_t *r)
{
    bbw_default_config(&r->cfg);
    bbw_init(&r->ctrl);
    r->demand_ctr = 0U;
    r->feedback_ctr = 0U;
    (void)memset(&r->last, 0, sizeof(r->last));
}

static void rig_cycle(rig_t *r, const bbw_demand_t *d, const bbw_feedback_t *fb)
{
    bbw_can_frame_t f;
    if (d != NULL) {
        bbw_pack_demand(d, r->demand_ctr, &f);
        r->demand_ctr = (uint8_t)((r->demand_ctr + 1U) & 0x0FU);
        bbw_rx(&r->ctrl, &r->cfg, &f);
    }
    if (fb != NULL) {
        bbw_pack_feedback(fb, r->feedback_ctr, &f);
        r->feedback_ctr = (uint8_t)((r->feedback_ctr + 1U) & 0x0FU);
        bbw_rx(&r->ctrl, &r->cfg, &f);
    }
    bbw_step(&r->ctrl, &r->cfg, &f);
    bbw_unpack_command(&f, &r->last);
}

static void test_waits_in_init_for_both_inputs(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    rig_init(&r);
    rig_cycle(&r, &d, NULL);
    CHECK(r.ctrl.state == BBW_STATE_INIT);
    CHECK(r.last.regen_cmd_n == 0.0F);
    rig_cycle(&r, &d, &(bbw_feedback_t){0.0F, 0.0F});
    CHECK(r.ctrl.state == BBW_STATE_NORMAL);
}

static void test_normal_blending_law(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {3000.0F, 4000.0F};
    rig_init(&r);
    rig_cycle(&r, &d, &fb);
    /* caliper gets target - engine - regen_ff = 8000 - 1000 - 4000 */
    CHECK_NEAR(r.last.caliper_cmd_n, 3000.0F, 0.5F);
    CHECK_NEAR(r.last.regen_cmd_n, 4000.0F, 0.5F);
    /* caliper lagging at 1000 N: regen covers the gap, up to its limit */
    fb.caliper_measured_n = 1000.0F;
    rig_cycle(&r, &d, &fb);
    CHECK_NEAR(r.last.regen_cmd_n, 4000.0F, 0.5F);
    d.regen_limit_n = 10000.0F;
    rig_cycle(&r, &d, &fb);
    CHECK_NEAR(r.last.regen_cmd_n, 6000.0F, 0.5F);
    /* engine braking larger than the target: nothing from the brakes */
    d.engine_estimate_n = 9000.0F;
    rig_cycle(&r, &d, &fb);
    CHECK(r.last.caliper_cmd_n == 0.0F);
    CHECK(r.last.regen_cmd_n == 0.0F);
}

static void test_lost_demand_degrades_then_latches_safe(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {3000.0F, 4000.0F};
    int i;
    rig_init(&r);
    for (i = 0; i < 10; i++) {
        rig_cycle(&r, &d, &fb);
    }
    for (i = 0; i < 5; i++) {
        rig_cycle(&r, NULL, &fb);
    }
    CHECK(r.ctrl.state == BBW_STATE_NORMAL); /* 5 ms of silence is tolerated */
    rig_cycle(&r, NULL, &fb);
    CHECK(r.ctrl.state == BBW_STATE_DEGRADED);
    CHECK(r.last.regen_cmd_n < 4000.0F); /* regen being withdrawn */
    CHECK(r.last.caliper_cmd_n > 3000.0F); /* caliper taking over */
    for (i = 0; i < 15; i++) {
        rig_cycle(&r, NULL, &fb);
    }
    CHECK(r.ctrl.state == BBW_STATE_SAFE);
    CHECK(r.last.regen_cmd_n == 0.0F);
    CHECK(r.last.caliper_cmd_n == 0.0F);
    CHECK((r.ctrl.faults & BBW_FAULT_DEMAND_TIMEOUT) != 0U);
    for (i = 0; i < 20; i++) {
        rig_cycle(&r, &d, &fb); /* data back: SAFE stays latched */
    }
    CHECK(r.ctrl.state == BBW_STATE_SAFE);
}

static void test_short_gap_recovers(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {3000.0F, 4000.0F};
    int i;
    rig_init(&r);
    rig_cycle(&r, &d, &fb);
    for (i = 0; i < 8; i++) {
        rig_cycle(&r, NULL, &fb);
    }
    CHECK(r.ctrl.state == BBW_STATE_DEGRADED);
    rig_cycle(&r, &d, &fb);
    CHECK(r.ctrl.state == BBW_STATE_NORMAL);
}

static void test_corrupt_frames_are_rejected(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {3000.0F, 4000.0F};
    bbw_can_frame_t f;
    rig_init(&r);
    rig_cycle(&r, &d, &fb);
    d.rear_target_n = 20000.0F;
    bbw_pack_demand(&d, r.demand_ctr, &f);
    f.data[0] ^= 0x01U;
    bbw_rx(&r.ctrl, &r.cfg, &f);
    CHECK((r.ctrl.faults & BBW_FAULT_E2E) != 0U);
    CHECK_NEAR(r.ctrl.demand.rear_target_n, 8000.0F, 0.5F); /* kept the good value */
}

static void test_stuck_caliper_is_caught(void)
{
    rig_t r;
    bbw_demand_t d = {12000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {0.0F, 4000.0F}; /* caliper never builds force */
    int i;
    int safe_at = -1;
    rig_init(&r);
    for (i = 0; i < 200; i++) {
        rig_cycle(&r, &d, &fb);
        if ((safe_at < 0) && (r.ctrl.state == BBW_STATE_SAFE)) {
            safe_at = i;
        }
    }
    CHECK((r.ctrl.faults & BBW_FAULT_CALIPER) != 0U);
    CHECK((safe_at > 30) && (safe_at < 100));
}

static void test_without_safety_stale_data_is_used_forever(void)
{
    rig_t r;
    bbw_demand_t d = {8000.0F, 1000.0F, 4000.0F};
    bbw_feedback_t fb = {3000.0F, 4000.0F};
    int i;
    rig_init(&r);
    r.cfg.safety_enabled = 0U;
    rig_cycle(&r, &d, &fb);
    for (i = 0; i < 100; i++) {
        rig_cycle(&r, NULL, &fb);
    }
    CHECK(r.ctrl.state == BBW_STATE_NORMAL);
    CHECK_NEAR(r.last.regen_cmd_n, 4000.0F, 0.5F);
}

int main(void)
{
    RUN(test_crc8_matches_sae_j1850_check_value);
    RUN(test_force_scaling_rounds_and_saturates);
    RUN(test_demand_round_trip);
    RUN(test_command_carries_state);
    RUN(test_e2e_detects_corruption_and_stale_frames);
    RUN(test_waits_in_init_for_both_inputs);
    RUN(test_normal_blending_law);
    RUN(test_lost_demand_degrades_then_latches_safe);
    RUN(test_short_gap_recovers);
    RUN(test_corrupt_frames_are_rejected);
    RUN(test_stuck_caliper_is_caught);
    RUN(test_without_safety_stale_data_is_used_forever);
    return REPORT();
}
