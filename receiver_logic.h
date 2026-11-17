// receiver_logic.h - what the Pico receiver does with each LoRa packet.
//
// No Pico SDK code here, so the same file runs in the firmware (receiver_pico.c),
// in the unit tests and in the PC simulator (tests/).
//
// Every setting below can be overridden from CMake, e.g.
//   target_compile_definitions(lora_receiver PRIVATE SERVO_CW_IS_LONGER_PULSE=1)

#ifndef RECEIVER_LOGIC_H
#define RECEIVER_LOGIC_H

#include <stdint.h>
#include "release_protocol.h"

// ---- Servo travel, as positions in degrees CLOCKWISE (see release_protocol.h)
#ifndef SERVO_STEP_DEG
#define SERVO_STEP_DEG       45   // how far one release command turns the servo
#endif
#ifndef SERVO_START_DEG
#define SERVO_START_DEG      RP_POS_CENTER  // position at power-up
#endif
#ifndef SERVO_MIN_DEG
#define SERVO_MIN_DEG        RP_POS_MIN     // never turn past these two
#endif
#ifndef SERVO_MAX_DEG
#define SERVO_MAX_DEG        RP_POS_MAX
#endif

// ---- MG995 pulse widths (50 Hz). These map to the servo's full ~180 deg range.
// If 45 deg commands turn noticeably less or more than 45 deg, adjust these two.
// If the servo buzzes against its end stop at 0 or 180, narrow them (or the limits above).
#ifndef SERVO_PULSE_MIN_US
#define SERVO_PULSE_MIN_US   500
#endif
#ifndef SERVO_PULSE_MAX_US
#define SERVO_PULSE_MAX_US   2500
#endif

// Which way is clockwise? The default (0) assumes a LONGER pulse turns the horn
// counter-clockwise, which is common but varies between servos. If RELEASE_LEFT
// turns your servo counter-clockwise, set this to 1.
#ifndef SERVO_CW_IS_LONGER_PULSE
#define SERVO_CW_IS_LONGER_PULSE 0
#endif

typedef struct {
    int      position_deg;       // current servo position (clockwise degrees)
    uint32_t moves;              // release commands that moved the servo
    uint32_t packets_ignored;    // packets that weren't a 1-byte command
} receiver_t;

void receiver_init(receiver_t *r);

// Handles one LoRa packet (the bytes that arrived in one burst on the UART).
// Only a packet of exactly one known command byte is accepted; anything else is
// ignored, so stray radio traffic can't trigger a release.
// Writes the answer to reply[] and returns its length (RP_REPLY_LEN), or returns 0
// if the packet is ignored and nothing should be sent back.
int receiver_handle_packet(receiver_t *r, const uint8_t *data, int len, uint8_t reply[RP_REPLY_LEN]);

// Servo pulse width in microseconds for a position (clamped to SERVO_MIN/MAX_DEG).
uint16_t servo_pulse_us(int position_deg);

#endif  // RECEIVER_LOGIC_H
