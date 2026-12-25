/**
 * @file bbw_can.c
 * @brief Packing, unpacking and end-to-end protection of the brake-by-wire CAN frames.
 */
#include "bbw_can.h"

#define CRC8_POLY (0x1DU)
#define CRC8_INIT (0xFFU)
#define CRC8_XOR  (0xFFU)
#define COUNTER_MASK (0x0FU)

uint8_t bbw_crc8(const uint8_t *data, uint8_t len, uint8_t init)
{
    uint8_t crc = init;
    uint8_t i;
    uint8_t bit;
    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((uint8_t)(crc << 1U) ^ CRC8_POLY);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

uint16_t bbw_force_to_raw(float force_n)
{
    float f = force_n;
    uint16_t raw;
    if (!(f > 0.0F)) {          /* also catches NaN */
        raw = 0U;
    } else if (f >= BBW_FORCE_MAX_N) {
        raw = 0xFFFFU;
    } else {
        float scaled = (f / BBW_FORCE_LSB_N) + 0.5F; /* round to nearest */
        raw = (uint16_t)scaled;
    }
    return raw;
}

float bbw_raw_to_force(uint16_t raw)
{
    return (float)raw * BBW_FORCE_LSB_N;
}

static void put_u16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static uint16_t get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | (uint16_t)((uint16_t)src[1] << 8U));
}

static uint8_t frame_crc(const bbw_can_frame_t *frame)
{
    uint8_t crc = bbw_crc8(frame->data, 7U, CRC8_INIT);
    uint8_t id_low = (uint8_t)(frame->id & 0xFFU);
    crc = bbw_crc8(&id_low, 1U, crc);
    return (uint8_t)(crc ^ CRC8_XOR);
}

static void finish(bbw_can_frame_t *frame, uint16_t id, uint8_t counter, uint8_t upper)
{
    frame->id = id;
    frame->data[6] = (uint8_t)((counter & COUNTER_MASK) | (uint8_t)((upper & 0x0FU) << 4U));
    frame->data[7] = frame_crc(frame);
}

void bbw_pack_demand(const bbw_demand_t *sig, uint8_t counter, bbw_can_frame_t *frame)
{
    put_u16(&frame->data[0], bbw_force_to_raw(sig->rear_target_n));
    put_u16(&frame->data[2], bbw_force_to_raw(sig->engine_estimate_n));
    put_u16(&frame->data[4], bbw_force_to_raw(sig->regen_limit_n));
    finish(frame, BBW_CAN_ID_DEMAND, counter, 0U);
}

void bbw_pack_feedback(const bbw_feedback_t *sig, uint8_t counter, bbw_can_frame_t *frame)
{
    put_u16(&frame->data[0], bbw_force_to_raw(sig->caliper_measured_n));
    put_u16(&frame->data[2], bbw_force_to_raw(sig->regen_measured_n));
    put_u16(&frame->data[4], 0U);
    finish(frame, BBW_CAN_ID_FEEDBACK, counter, 0U);
}

void bbw_pack_command(const bbw_command_t *sig, uint8_t counter, bbw_can_frame_t *frame)
{
    put_u16(&frame->data[0], bbw_force_to_raw(sig->caliper_cmd_n));
    put_u16(&frame->data[2], bbw_force_to_raw(sig->regen_cmd_n));
    put_u16(&frame->data[4], 0U);
    finish(frame, BBW_CAN_ID_COMMAND, counter, sig->state);
}

bbw_e2e_status_t bbw_e2e_check(const bbw_can_frame_t *frame, uint16_t expected_id,
                               uint8_t *last_counter, uint8_t max_skip)
{
    bbw_e2e_status_t status = BBW_E2E_OK;
    uint8_t counter = (uint8_t)(frame->data[6] & COUNTER_MASK);
    if (frame->id != expected_id) {
        status = BBW_E2E_BAD_ID;
    } else if (frame_crc(frame) != frame->data[7]) {
        status = BBW_E2E_BAD_CRC;
    } else if (*last_counter <= COUNTER_MASK) {
        uint8_t delta = (uint8_t)((uint8_t)(counter - *last_counter) & COUNTER_MASK);
        if (delta == 0U) {
            status = BBW_E2E_REPEATED;
        } else if (delta > (uint8_t)(max_skip + 1U)) {
            status = BBW_E2E_SKIPPED;
        } else {
            status = BBW_E2E_OK;
        }
    } else {
        status = BBW_E2E_OK; /* first frame */
    }
    if ((status == BBW_E2E_OK) || (status == BBW_E2E_SKIPPED)) {
        *last_counter = counter; /* resynchronise after a gap */
    }
    return status;
}

void bbw_unpack_demand(const bbw_can_frame_t *frame, bbw_demand_t *sig)
{
    sig->rear_target_n = bbw_raw_to_force(get_u16(&frame->data[0]));
    sig->engine_estimate_n = bbw_raw_to_force(get_u16(&frame->data[2]));
    sig->regen_limit_n = bbw_raw_to_force(get_u16(&frame->data[4]));
}

void bbw_unpack_feedback(const bbw_can_frame_t *frame, bbw_feedback_t *sig)
{
    sig->caliper_measured_n = bbw_raw_to_force(get_u16(&frame->data[0]));
    sig->regen_measured_n = bbw_raw_to_force(get_u16(&frame->data[2]));
}

void bbw_unpack_command(const bbw_can_frame_t *frame, bbw_command_t *sig)
{
    sig->caliper_cmd_n = bbw_raw_to_force(get_u16(&frame->data[0]));
    sig->regen_cmd_n = bbw_raw_to_force(get_u16(&frame->data[2]));
    sig->state = (uint8_t)((frame->data[6] >> 4U) & 0x0FU);
}
