// release_protocol.h - the bytes the Pi 3 (transmitter) and the Pico (receiver) exchange.
//
// Shared by the Pico firmware (C) and the Pi 3 program (C++), so both sides always
// agree on the values. Both E32 modules are in transparent mode (mode 0), so every
// UART write becomes one LoRa packet on the other side.
//
// The Pi is the master: it sends one request and waits for the answer (or a timeout)
// before sending the next one. The Pico only talks when asked, so the two modules
// never transmit at the same time.
//
//   Pi -> Pico : 1 byte, alone in its packet       CMD_PING / CMD_RELEASE_LEFT / CMD_RELEASE_RIGHT
//   Pico -> Pi : 2 bytes [reply code, position]    RSP_*, position = servo angle in degrees
//
// Command bytes are >= 0x80 (never ASCII text, such as a Linux console sending boot
// messages through the E32), avoid the E32 configuration bytes C0-CF, and differ from
// each other in at least 4 bits, so one corrupted bit can't turn a ping into a release.
// The Pico also ignores any packet that isn't exactly 1 byte long.
//
// Position: 0..180 degrees measured CLOCKWISE, 90 = center (where the servo starts).
// RELEASE_LEFT turns 45 deg clockwise (+45), RELEASE_RIGHT 45 deg counter-clockwise (-45).
// Reply codes are >= 0xE0 and positions <= 180, so the two can never be confused.

#ifndef RELEASE_PROTOCOL_H
#define RELEASE_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

// ---- Pi 3 -> Pico (1 byte)
#define RP_CMD_PING           0xA5u  // heartbeat: "are you there?"
#define RP_CMD_RELEASE_LEFT   0xD1u  // turn 45 deg clockwise
#define RP_CMD_RELEASE_RIGHT  0xDEu  // turn 45 deg counter-clockwise

// ---- Pico -> Pi 3 (2 bytes: code, position)
#define RP_RSP_PONG           0xE0u  // answer to PING
#define RP_RSP_LEFT_DONE      0xE1u  // RELEASE_LEFT done, servo moved
#define RP_RSP_RIGHT_DONE     0xE2u  // RELEASE_RIGHT done, servo moved
#define RP_RSP_LEFT_LIMIT     0xE5u  // RELEASE_LEFT received, but the servo is already at its end
#define RP_RSP_RIGHT_LIMIT    0xE6u  // RELEASE_RIGHT received, but the servo is already at its end

#define RP_REPLY_LEN          2

#define RP_POS_MIN            0
#define RP_POS_CENTER         90
#define RP_POS_MAX            180

static inline bool rp_is_command(uint8_t b) {
    return b == RP_CMD_PING || b == RP_CMD_RELEASE_LEFT || b == RP_CMD_RELEASE_RIGHT;
}

static inline bool rp_is_reply_code(uint8_t b) {
    return b == RP_RSP_PONG || b == RP_RSP_LEFT_DONE || b == RP_RSP_RIGHT_DONE ||
           b == RP_RSP_LEFT_LIMIT || b == RP_RSP_RIGHT_LIMIT;
}

// The command a reply code answers, or 0 if it isn't a reply code.
static inline uint8_t rp_reply_command(uint8_t code) {
    switch (code) {
    case RP_RSP_PONG:        return RP_CMD_PING;
    case RP_RSP_LEFT_DONE:
    case RP_RSP_LEFT_LIMIT:  return RP_CMD_RELEASE_LEFT;
    case RP_RSP_RIGHT_DONE:
    case RP_RSP_RIGHT_LIMIT: return RP_CMD_RELEASE_RIGHT;
    default:                 return 0;
    }
}

// Byte-by-byte reply parser for the Pi side. Tolerates replies split over several
// reads, several replies in one read, and stray bytes in between.
typedef struct {
    uint8_t code;  // reply code waiting for its position byte, 0 = none
} rp_parser_t;

static inline void rp_parser_reset(rp_parser_t *p) { p->code = 0; }

// Feeds one received byte. Returns true when a full reply is complete and stores it
// in *code and *position.
static inline bool rp_parser_feed(rp_parser_t *p, uint8_t b, uint8_t *code, uint8_t *position) {
    if (rp_is_reply_code(b)) {  // a new reply starts (drops an unfinished one)
        p->code = b;
        return false;
    }
    if (p->code != 0 && b <= RP_POS_MAX) {
        *code = p->code;
        *position = b;
        p->code = 0;
        return true;
    }
    p->code = 0;  // stray byte
    return false;
}

#endif  // RELEASE_PROTOCOL_H
