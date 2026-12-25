/**
 * @file bbw_ctrl.h
 * @brief Rear brake-by-wire controller: blends friction brake and regeneration so the
 *        rear axle delivers exactly its share of braking, with a safe-state machine.
 *
 * Written for a small automotive microcontroller: no heap, no recursion, no floating
 * point exceptions, fixed 1 ms task, all state in one struct owned by the caller.
 *
 * Control law (NORMAL state), from BrakeLab phase 5:
 *   regen_ff    = min(regen_limit, max(target - engine, 0))
 *   caliper_cmd = max(target - engine - regen_ff, 0)
 *   regen_cmd   = min(regen_limit, max(target - engine - caliper_measured, 0))
 * The fast electric machine trims whatever the slow caliper has not delivered yet.
 *
 * States:
 *   INIT      waiting for the first valid demand and feedback frames
 *   NORMAL    blending as above
 *   DEGRADED  demand or feedback stale for > degraded_after_ms: regen ramps out, the
 *             caliper takes the whole rear target (recovers when data returns)
 *   SAFE      latched: data stale for > safe_after_ms, or the caliper does not follow
 *             its command. Regen ramps out, caliper command 0, and the vehicle uses
 *             its hydraulic backup rear brake. Leaves only on bbw_init().
 */
#ifndef BBW_CTRL_H
#define BBW_CTRL_H

#include <stdint.h>
#include "bbw_can.h"

typedef enum {
    BBW_STATE_INIT = 0,
    BBW_STATE_NORMAL = 1,
    BBW_STATE_DEGRADED = 2,
    BBW_STATE_SAFE = 3
} bbw_state_t;

/* Fault flags (bitmask in bbw_ctrl_t.faults). */
#define BBW_FAULT_DEMAND_TIMEOUT    (0x01U)
#define BBW_FAULT_FEEDBACK_TIMEOUT  (0x02U)
#define BBW_FAULT_E2E               (0x04U)
#define BBW_FAULT_CALIPER           (0x08U)

typedef struct {
    float dt_s;                   /**< task period, s */
    uint16_t degraded_after_ms;   /**< stale input -> DEGRADED */
    uint16_t safe_after_ms;       /**< stale input -> SAFE */
    float regen_ramp_n_per_s;     /**< how fast regen is withdrawn when leaving NORMAL */
    float caliper_tau_s;          /**< expected caliper time constant (plausibility model) */
    float plaus_abs_n;            /**< caliper deviation allowed, absolute part */
    float plaus_rel;              /**< caliper deviation allowed, relative part */
    uint16_t plaus_after_ms;      /**< deviation must persist this long -> SAFE */
    uint8_t max_counter_skip;     /**< lost frames tolerated by the E2E check */
    uint8_t safety_enabled;       /**< 0 = no E2E/timeout/plausibility (for comparison only) */
} bbw_config_t;

typedef struct {
    bbw_state_t state;
    bbw_demand_t demand;          /**< last accepted demand */
    bbw_feedback_t feedback;      /**< last accepted feedback */
    uint16_t demand_age_ms;
    uint16_t feedback_age_ms;
    uint8_t demand_counter;
    uint8_t feedback_counter;
    uint8_t tx_counter;
    uint8_t have_demand;
    uint8_t have_feedback;
    float caliper_cmd_n;
    float regen_cmd_n;
    float caliper_model_n;
    uint16_t plaus_ms;
    uint8_t faults;
    uint16_t e2e_errors;
} bbw_ctrl_t;

/** Default calibration for a 1 ms task. */
void bbw_default_config(bbw_config_t *cfg);

/** Reset the controller (power-up or after a SAFE latch has been cleared). */
void bbw_init(bbw_ctrl_t *ctrl);

/** Handle one received CAN frame (demand or feedback; others are ignored). */
void bbw_rx(bbw_ctrl_t *ctrl, const bbw_config_t *cfg, const bbw_can_frame_t *frame);

/** Run one control cycle and build the command frame to transmit. */
void bbw_step(bbw_ctrl_t *ctrl, const bbw_config_t *cfg, bbw_can_frame_t *tx);

#endif /* BBW_CTRL_H */
