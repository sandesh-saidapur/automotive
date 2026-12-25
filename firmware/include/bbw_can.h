/**
 * @file bbw_can.h
 * @brief CAN messages between the vehicle (simulation) and the rear brake-by-wire ECU.
 *
 * All frames are 8 bytes, little-endian signals, with AUTOSAR-E2E-style protection:
 * a 4-bit alive counter and a CRC-8 (SAE J1850, polynomial 0x1D) over the data
 * bytes and the message ID.
 *
 *  ID     Name          Dir        Period  Signals
 *  0x110  BBW_DEMAND    car->ECU   1 ms    rear target force, engine braking
 *                                          estimate, regen force limit (0.5 N/bit)
 *  0x111  BBW_FEEDBACK  car->ECU   1 ms    measured caliper force (0.5 N/bit),
 *                                          measured regen force (0.5 N/bit)
 *  0x210  BBW_COMMAND   ECU->car   1 ms    caliper force command, regen force command
 *                                          (0.5 N/bit), ECU state
 *
 * Byte layout (all three frames):
 *   [0..1] signal A  [2..3] signal B  [4..5] signal C (0 if unused)
 *   [6]    bits 0..3 alive counter, bits 4..7 reserved / state
 *   [7]    CRC-8 over bytes 0..6 and the low byte of the ID
 */
#ifndef BBW_CAN_H
#define BBW_CAN_H

#include <stdint.h>

#define BBW_CAN_ID_DEMAND   (0x110U)
#define BBW_CAN_ID_FEEDBACK (0x111U)
#define BBW_CAN_ID_COMMAND  (0x210U)

#define BBW_CAN_DLC         (8U)
#define BBW_FORCE_LSB_N     (0.5F)
#define BBW_FORCE_MAX_N     (32767.5F)

typedef struct {
    uint16_t id;
    uint8_t data[BBW_CAN_DLC];
} bbw_can_frame_t;

typedef enum {
    BBW_E2E_OK = 0,
    BBW_E2E_BAD_ID,
    BBW_E2E_BAD_CRC,
    BBW_E2E_REPEATED,   /* alive counter did not change: stale or frozen sender */
    BBW_E2E_SKIPPED     /* counter jumped more than allowed: frames lost */
} bbw_e2e_status_t;

/** Signals of BBW_DEMAND, in newtons. */
typedef struct {
    float rear_target_n;
    float engine_estimate_n;
    float regen_limit_n;
} bbw_demand_t;

/** Signals of BBW_FEEDBACK, in newtons. */
typedef struct {
    float caliper_measured_n;
    float regen_measured_n;
} bbw_feedback_t;

/** Signals of BBW_COMMAND. */
typedef struct {
    float caliper_cmd_n;
    float regen_cmd_n;
    uint8_t state; /* bbw_state_t */
} bbw_command_t;

uint8_t bbw_crc8(const uint8_t *data, uint8_t len, uint8_t init);

uint16_t bbw_force_to_raw(float force_n);
float bbw_raw_to_force(uint16_t raw);

void bbw_pack_demand(const bbw_demand_t *sig, uint8_t counter, bbw_can_frame_t *frame);
void bbw_pack_feedback(const bbw_feedback_t *sig, uint8_t counter, bbw_can_frame_t *frame);
void bbw_pack_command(const bbw_command_t *sig, uint8_t counter, bbw_can_frame_t *frame);

/**
 * Check a received frame. @p last_counter holds the previous good counter (0xFF if none)
 * and is updated when the frame is accepted. Up to @p max_skip lost frames are tolerated.
 */
bbw_e2e_status_t bbw_e2e_check(const bbw_can_frame_t *frame, uint16_t expected_id,
                               uint8_t *last_counter, uint8_t max_skip);

void bbw_unpack_demand(const bbw_can_frame_t *frame, bbw_demand_t *sig);
void bbw_unpack_feedback(const bbw_can_frame_t *frame, bbw_feedback_t *sig);
void bbw_unpack_command(const bbw_can_frame_t *frame, bbw_command_t *sig);

#endif /* BBW_CAN_H */
