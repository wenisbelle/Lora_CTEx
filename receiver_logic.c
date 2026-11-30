// receiver_logic.c - see receiver_logic.h.

#include "receiver_logic.h"

#if SERVO_MIN_DEG < RP_POS_MIN || SERVO_MAX_DEG > RP_POS_MAX || SERVO_MIN_DEG >= SERVO_MAX_DEG
#error "SERVO_MIN_DEG/SERVO_MAX_DEG must be inside 0..180"
#endif
#if SERVO_START_DEG < SERVO_MIN_DEG || SERVO_START_DEG > SERVO_MAX_DEG
#error "SERVO_START_DEG must be between SERVO_MIN_DEG and SERVO_MAX_DEG"
#endif
#if SERVO_STEP_DEG <= 0
#error "SERVO_STEP_DEG must be positive"
#endif
#if SERVO_SPIN_US <= 0 || SERVO_MS_PER_TURN <= 0
#error "SERVO_SPIN_US and SERVO_MS_PER_TURN must be positive"
#endif
#if SERVO_NEUTRAL_US - SERVO_SPIN_US < SERVO_PULSE_LIMIT_MIN_US || SERVO_NEUTRAL_US + SERVO_SPIN_US > SERVO_PULSE_LIMIT_MAX_US
#error "SERVO_NEUTRAL_US +- SERVO_SPIN_US must stay inside 500..2500 us"
#endif
#if SERVO_STOP_MS < 20
#error "SERVO_STOP_MS must be at least 20 (one neutral pulse)"
#endif

static int clamp_position(int deg) {
    if (deg < SERVO_MIN_DEG) return SERVO_MIN_DEG;
    if (deg > SERVO_MAX_DEG) return SERVO_MAX_DEG;
    return deg;
}

void receiver_init(receiver_t *r) {
    r->position_deg    = SERVO_START_DEG;
    r->moves           = 0;
    r->packets_ignored = 0;
}

// Turns the servo by delta degrees. Returns done_code if it moved, limit_code if it
// was already at the end of its travel.
static uint8_t turn(receiver_t *r, int delta, uint8_t done_code, uint8_t limit_code) {
    const int target = clamp_position(r->position_deg + delta);
    if (target == r->position_deg) return limit_code;
    r->position_deg = target;
    r->moves++;
    return done_code;
}

int receiver_handle_packet(receiver_t *r, const uint8_t *data, int len, uint8_t reply[RP_REPLY_LEN]) {
    if (len != 1 || !rp_is_command(data[0])) {
        r->packets_ignored++;
        return 0;
    }

    uint8_t code;
    switch (data[0]) {
    case RP_CMD_RELEASE_LEFT:   // clockwise
        code = turn(r, +SERVO_STEP_DEG, RP_RSP_LEFT_DONE, RP_RSP_LEFT_LIMIT);
        break;
    case RP_CMD_RELEASE_RIGHT:  // counter-clockwise
        code = turn(r, -SERVO_STEP_DEG, RP_RSP_RIGHT_DONE, RP_RSP_RIGHT_LIMIT);
        break;
    default:                    // RP_CMD_PING
        code = RP_RSP_PONG;
        break;
    }

    reply[0] = code;
    reply[1] = (uint8_t)r->position_deg;
    return RP_REPLY_LEN;
}

uint16_t servo_spin_pulse_us(const servo_cal_t *cal, int dir) {
    int longer = dir > 0 ? 1 : dir < 0 ? -1 : 0;  // +1 = clockwise
    if (!SERVO_CW_IS_LONGER_PULSE) longer = -longer;  // now +1 = longer pulse
    int us = cal->neutral_us + longer * cal->spin_us;
    if (us < SERVO_PULSE_LIMIT_MIN_US) us = SERVO_PULSE_LIMIT_MIN_US;
    if (us > SERVO_PULSE_LIMIT_MAX_US) us = SERVO_PULSE_LIMIT_MAX_US;
    return (uint16_t)us;
}

uint32_t servo_spin_ms(const servo_cal_t *cal, int delta_deg) {
    if (delta_deg == 0 || cal->ms_per_turn <= 0) return 0;
    const uint32_t deg = (uint32_t)(delta_deg < 0 ? -delta_deg : delta_deg);
    const uint32_t ms = (deg * (uint32_t)cal->ms_per_turn + 180u) / 360u;  // rounded
    return ms ? ms : 1;
}
