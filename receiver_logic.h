// receiver_logic.h - what the Pico receiver does with each LoRa packet.
//
// No Pico SDK code here, so the same file runs in the firmware (receiver_pico.c),
// in the unit tests and in the PC simulator (tests/).
//
// Every setting below can be overridden from CMake, e.g.
//   target_compile_definitions(lora_receiver PRIVATE SERVO_NEUTRAL_US=1460)
// (CMakeLists.txt sets the servo calibration once, in SERVO_SETTINGS, for all Pico targets.)

#ifndef RECEIVER_LOGIC_H
#define RECEIVER_LOGIC_H

#include <stdint.h>
#include "release_protocol.h"

// ---- Servo travel, as positions in degrees CLOCKWISE (see release_protocol.h).
// The MG995 360 can't report or hold an angle, so these positions are ESTIMATES, counted
// from where the horn was at power-up (SERVO_START_DEG). Put the horn at its center
// position before powering the Pico.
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

// ---- MG995 360 deg (continuous rotation), 50 Hz PWM.
// The pulse width sets speed and direction, not an angle: SERVO_NEUTRAL_US stops it, a
// longer or shorter pulse spins it one way or the other. A turn of N degrees is "spin for
// N/360 of SERVO_MS_PER_TURN, then stop". These values differ between servos: set them in
// SERVO_SETTINGS (CMakeLists.txt) and check them with test_servo_pico.
#ifndef SERVO_NEUTRAL_US
#define SERVO_NEUTRAL_US     1500  // pulse at which the servo stands still
#endif
#ifndef SERVO_SPIN_US
#define SERVO_SPIN_US        200   // spin pulse = neutral +- this. Bigger = faster
#endif
#ifndef SERVO_MS_PER_TURN
#define SERVO_MS_PER_TURN    2000  // time one full turn takes at that speed
#endif
#ifndef SERVO_STOP_MS
#define SERVO_STOP_MS        200   // after a turn: neutral pulse this long, then no pulses at all
#endif

// Which way is clockwise? The default (0) assumes a pulse LONGER than neutral turns the
// horn counter-clockwise, which is common but varies between servos. If RELEASE_LEFT
// turns your servo counter-clockwise, set this to 1.
#ifndef SERVO_CW_IS_LONGER_PULSE
#define SERVO_CW_IS_LONGER_PULSE 0
#endif

// Pulse widths are always kept inside this range, whatever the settings.
#define SERVO_PULSE_LIMIT_MIN_US  500
#define SERVO_PULSE_LIMIT_MAX_US  2500

// The calibration as values, so code (and the unit tests) can pass other values.
typedef struct {
    int neutral_us;    // SERVO_NEUTRAL_US
    int spin_us;       // SERVO_SPIN_US
    int ms_per_turn;   // SERVO_MS_PER_TURN
} servo_cal_t;

#define SERVO_CAL_DEFAULT {SERVO_NEUTRAL_US, SERVO_SPIN_US, SERVO_MS_PER_TURN}

typedef struct {
    int      position_deg;       // estimated servo position (clockwise degrees)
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

// Pulse width in microseconds that spins the servo: dir > 0 clockwise, dir < 0
// counter-clockwise (only the sign counts), 0 = neutral (stand still).
uint16_t servo_spin_pulse_us(const servo_cal_t *cal, int dir);

// How long to spin, in ms, to turn delta_deg (either sign). 0 only for delta_deg == 0.
uint32_t servo_spin_ms(const servo_cal_t *cal, int delta_deg);

#endif  // RECEIVER_LOGIC_H
