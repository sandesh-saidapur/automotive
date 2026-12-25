/**
 * @file bbw_ctrl.c
 * @brief Rear brake-by-wire controller and safe-state machine.
 */
#include "bbw_ctrl.h"

static float clamp_min0(float x)
{
    return (x > 0.0F) ? x : 0.0F;
}

static float min_f(float a, float b)
{
    return (a < b) ? a : b;
}

static float abs_f(float x)
{
    return (x < 0.0F) ? -x : x;
}

static uint16_t age_inc(uint16_t age)
{
    return (age < 0xFFFFU) ? (uint16_t)(age + 1U) : age;
}

static float ramp_down(float value, float step)
{
    return (value > step) ? (value - step) : 0.0F;
}

void bbw_default_config(bbw_config_t *cfg)
{
    cfg->dt_s = 0.001F;
    cfg->degraded_after_ms = 5U;
    cfg->safe_after_ms = 20U;
    cfg->regen_ramp_n_per_s = 400000.0F;   /* 8 kN of regen withdrawn in 20 ms */
    cfg->caliper_tau_s = 0.030F;
    cfg->plaus_abs_n = 800.0F;
    cfg->plaus_rel = 0.25F;
    cfg->plaus_after_ms = 30U;
    cfg->max_counter_skip = 2U;
    cfg->safety_enabled = 1U;
}

void bbw_init(bbw_ctrl_t *ctrl)
{
    ctrl->state = BBW_STATE_INIT;
    ctrl->demand.rear_target_n = 0.0F;
    ctrl->demand.engine_estimate_n = 0.0F;
    ctrl->demand.regen_limit_n = 0.0F;
    ctrl->feedback.caliper_measured_n = 0.0F;
    ctrl->feedback.regen_measured_n = 0.0F;
    ctrl->demand_age_ms = 0xFFFFU;
    ctrl->feedback_age_ms = 0xFFFFU;
    ctrl->demand_counter = 0xFFU;
    ctrl->feedback_counter = 0xFFU;
    ctrl->tx_counter = 0U;
    ctrl->have_demand = 0U;
    ctrl->have_feedback = 0U;
    ctrl->caliper_cmd_n = 0.0F;
    ctrl->regen_cmd_n = 0.0F;
    ctrl->caliper_model_n = 0.0F;
    ctrl->plaus_ms = 0U;
    ctrl->faults = 0U;
    ctrl->e2e_errors = 0U;
}

void bbw_rx(bbw_ctrl_t *ctrl, const bbw_config_t *cfg, const bbw_can_frame_t *frame)
{
    bbw_e2e_status_t st;
    if (frame->id == BBW_CAN_ID_DEMAND) {
        st = bbw_e2e_check(frame, BBW_CAN_ID_DEMAND, &ctrl->demand_counter,
                           cfg->max_counter_skip);
        if ((st == BBW_E2E_OK) || (cfg->safety_enabled == 0U)) {
            bbw_unpack_demand(frame, &ctrl->demand);
            ctrl->demand_age_ms = 0U;
            ctrl->have_demand = 1U;
        } else {
            ctrl->e2e_errors = age_inc(ctrl->e2e_errors);
            ctrl->faults |= BBW_FAULT_E2E;
        }
    } else if (frame->id == BBW_CAN_ID_FEEDBACK) {
        st = bbw_e2e_check(frame, BBW_CAN_ID_FEEDBACK, &ctrl->feedback_counter,
                           cfg->max_counter_skip);
        if ((st == BBW_E2E_OK) || (cfg->safety_enabled == 0U)) {
            bbw_unpack_feedback(frame, &ctrl->feedback);
            ctrl->feedback_age_ms = 0U;
            ctrl->have_feedback = 1U;
        } else {
            ctrl->e2e_errors = age_inc(ctrl->e2e_errors);
            ctrl->faults |= BBW_FAULT_E2E;
        }
    } else {
        /* not for us */
    }
}

static void update_state(bbw_ctrl_t *ctrl, const bbw_config_t *cfg)
{
    uint16_t stale = (ctrl->demand_age_ms > ctrl->feedback_age_ms) ? ctrl->demand_age_ms
                                                                    : ctrl->feedback_age_ms;
    if (ctrl->demand_age_ms > cfg->degraded_after_ms) {
        ctrl->faults |= BBW_FAULT_DEMAND_TIMEOUT;
    }
    if (ctrl->feedback_age_ms > cfg->degraded_after_ms) {
        ctrl->faults |= BBW_FAULT_FEEDBACK_TIMEOUT;
    }
    if (cfg->safety_enabled == 0U) {
        if ((ctrl->have_demand != 0U) && (ctrl->have_feedback != 0U)) {
            ctrl->state = BBW_STATE_NORMAL;
        }
    } else if (ctrl->state == BBW_STATE_SAFE) {
        /* latched */
    } else if (ctrl->state == BBW_STATE_INIT) {
        if ((ctrl->have_demand != 0U) && (ctrl->have_feedback != 0U) &&
            (stale <= cfg->degraded_after_ms)) {
            ctrl->state = BBW_STATE_NORMAL;
        }
    } else if ((stale > cfg->safe_after_ms) || ((ctrl->faults & BBW_FAULT_CALIPER) != 0U)) {
        ctrl->state = BBW_STATE_SAFE;
    } else if (stale > cfg->degraded_after_ms) {
        ctrl->state = BBW_STATE_DEGRADED;
    } else {
        ctrl->state = BBW_STATE_NORMAL;
    }
}

static void check_caliper(bbw_ctrl_t *ctrl, const bbw_config_t *cfg)
{
    /* Expected caliper force: first-order response to what we commanded. */
    float a = cfg->dt_s / (cfg->caliper_tau_s + cfg->dt_s);
    ctrl->caliper_model_n += a * (ctrl->caliper_cmd_n - ctrl->caliper_model_n);
    if ((cfg->safety_enabled == 0U) || (ctrl->state != BBW_STATE_NORMAL)) {
        ctrl->plaus_ms = 0U;
    } else {
        float dev = abs_f(ctrl->feedback.caliper_measured_n - ctrl->caliper_model_n);
        float allowed = cfg->plaus_abs_n + (cfg->plaus_rel * ctrl->caliper_model_n);
        if (dev > allowed) {
            ctrl->plaus_ms = age_inc(ctrl->plaus_ms);
        } else {
            ctrl->plaus_ms = 0U;
        }
        if (ctrl->plaus_ms > cfg->plaus_after_ms) {
            ctrl->faults |= BBW_FAULT_CALIPER;
        }
    }
}

void bbw_step(bbw_ctrl_t *ctrl, const bbw_config_t *cfg, bbw_can_frame_t *tx)
{
    float target;
    float engine;
    float limit;
    float regen_ff;
    float ramp = cfg->regen_ramp_n_per_s * cfg->dt_s;
    bbw_command_t cmd;

    update_state(ctrl, cfg);

    target = ctrl->demand.rear_target_n;
    engine = ctrl->demand.engine_estimate_n;
    limit = ctrl->demand.regen_limit_n;

    switch (ctrl->state) {
    case BBW_STATE_NORMAL:
        regen_ff = min_f(limit, clamp_min0(target - engine));
        ctrl->caliper_cmd_n = clamp_min0(target - engine - regen_ff);
        ctrl->regen_cmd_n =
            min_f(limit, clamp_min0(target - engine - ctrl->feedback.caliper_measured_n));
        break;
    case BBW_STATE_DEGRADED:
        ctrl->regen_cmd_n = ramp_down(ctrl->regen_cmd_n, ramp);
        ctrl->caliper_cmd_n = clamp_min0(target - engine - ctrl->regen_cmd_n);
        break;
    case BBW_STATE_SAFE:
        ctrl->regen_cmd_n = ramp_down(ctrl->regen_cmd_n, ramp);
        ctrl->caliper_cmd_n = 0.0F;
        break;
    case BBW_STATE_INIT:
    default:
        ctrl->regen_cmd_n = 0.0F;
        ctrl->caliper_cmd_n = 0.0F;
        break;
    }
    check_caliper(ctrl, cfg);

    cmd.caliper_cmd_n = ctrl->caliper_cmd_n;
    cmd.regen_cmd_n = ctrl->regen_cmd_n;
    cmd.state = (uint8_t)ctrl->state;
    bbw_pack_command(&cmd, ctrl->tx_counter, tx);
    ctrl->tx_counter = (uint8_t)((ctrl->tx_counter + 1U) & 0x0FU);

    /* Inputs age by one task period until the next accepted frame. */
    ctrl->demand_age_ms = age_inc(ctrl->demand_age_ms);
    ctrl->feedback_age_ms = age_inc(ctrl->feedback_age_ms);
}
