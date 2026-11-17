// e32_settings.h - decodes the 6-byte E32 settings (the answer to C1 C1 C1 in mode 3).
//
// Used by the Pico receiver and the Pi 3 transmitter to check their own module at
// startup. The factory default is C0 00 00 1A 17 44:
// address 0x0000, UART 9600 8N1, air rate 2.4k, channel 0x17 (433 MHz), transparent.

#ifndef E32_SETTINGS_H
#define E32_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define E32_SETTINGS_LEN 6

// True if r looks like a settings answer at all.
static inline bool e32_settings_valid(const uint8_t r[E32_SETTINGS_LEN], int len) {
    return len == E32_SETTINGS_LEN && (r[0] == 0xC0 || r[0] == 0xC2);
}

static inline unsigned e32_uart_baud(const uint8_t r[E32_SETTINGS_LEN]) {
    static const unsigned baud[] = {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200};
    return baud[(r[3] >> 3) & 0x07];
}

// The code uses 9600 8N1 in mode 0.
static inline bool e32_uart_ok(const uint8_t r[E32_SETTINGS_LEN]) {
    const int parity = r[3] >> 6;
    return e32_uart_baud(r) == 9600 && (parity == 0 || parity == 3);
}

// Fixed transmission mode eats the first 3 bytes of every packet as address + channel,
// so a 1-byte command would never arrive. Both modules must be transparent.
static inline bool e32_fixed_mode(const uint8_t r[E32_SETTINGS_LEN]) { return r[5] & 0x80; }

static inline bool e32_settings_ok(const uint8_t r[E32_SETTINGS_LEN]) {
    return e32_uart_ok(r) && !e32_fixed_mode(r);
}

// One-line summary, e.g. "addr 0x0000, ch 0x17, air 2.4k, UART 9600 8N1, FEC on, transparent".
// The two modules must match on address, channel, air rate and FEC.
static inline void e32_describe(const uint8_t r[E32_SETTINGS_LEN], char *buf, size_t size) {
    static const char *const parity[] = {"8N1", "8O1", "8E1", "8N1"};
    static const char *const air[] = {"0.3k", "1.2k", "2.4k", "4.8k", "9.6k", "19.2k", "19.2k", "19.2k"};
    snprintf(buf, size, "addr 0x%02X%02X, ch 0x%02X, air %s, UART %u %s, FEC %s, %s",
             r[1], r[2], r[4], air[r[3] & 0x07], e32_uart_baud(r), parity[r[3] >> 6],
             (r[5] & 0x04) ? "on" : "off",
             e32_fixed_mode(r) ? "FIXED mode (must be transparent!)" : "transparent");
}

#endif  // E32_SETTINGS_H
