// test_receiver_logic.c - unit test of the Pico receiver logic, compiled for the PC.
// Built twice by tests/CMakeLists.txt: with the default settings, and with
// SERVO_CW_IS_LONGER_PULSE=1, SERVO_STEP_DEG=60 and another servo calibration.
// Exit code 0 = all passed.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "receiver_logic.h"

static int g_failed = 0;
static int g_checks = 0;

#define CHECK(cond)                                                       \
    do {                                                                  \
        g_checks++;                                                       \
        if (!(cond)) {                                                    \
            g_failed++;                                                   \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                 \
    } while (0)

static int clamp(int v) {
    return v < SERVO_MIN_DEG ? SERVO_MIN_DEG : v > SERVO_MAX_DEG ? SERVO_MAX_DEG : v;
}

// Sends one 1-byte packet; returns the reply length.
static int send1(receiver_t *r, uint8_t cmd, uint8_t reply[RP_REPLY_LEN]) {
    return receiver_handle_packet(r, &cmd, 1, reply);
}

static void test_ping(void) {
    printf("ping\n");
    receiver_t r;
    receiver_init(&r);
    CHECK(r.position_deg == SERVO_START_DEG);

    uint8_t reply[RP_REPLY_LEN];
    CHECK(send1(&r, RP_CMD_PING, reply) == RP_REPLY_LEN);
    CHECK(reply[0] == RP_RSP_PONG && reply[1] == SERVO_START_DEG);
    CHECK(r.position_deg == SERVO_START_DEG && r.moves == 0);
}

// Repeats one command until the servo reaches its end, checking every step.
static void run_to_end(receiver_t *r, uint8_t cmd, int delta, uint8_t done, uint8_t limit, int end) {
    uint8_t reply[RP_REPLY_LEN];
    for (int guard = 0; guard < 10 && r->position_deg != end; guard++) {
        const int expected = clamp(r->position_deg + delta);
        const uint32_t moves = r->moves;
        CHECK(send1(r, cmd, reply) == RP_REPLY_LEN);
        CHECK(reply[0] == done);
        CHECK(reply[1] == expected);
        CHECK(r->position_deg == expected);
        CHECK(r->moves == moves + 1);
    }
    CHECK(r->position_deg == end);

    // At the end: answered with LIMIT, not moved.
    const uint32_t moves = r->moves;
    CHECK(send1(r, cmd, reply) == RP_REPLY_LEN);
    CHECK(reply[0] == limit && reply[1] == end);
    CHECK(r->position_deg == end && r->moves == moves);
}

static void test_release(void) {
    printf("release left / right, step %d deg, travel %d..%d\n", SERVO_STEP_DEG, SERVO_MIN_DEG, SERVO_MAX_DEG);
    receiver_t r;
    receiver_init(&r);

    uint8_t reply[RP_REPLY_LEN];
    CHECK(send1(&r, RP_CMD_RELEASE_LEFT, reply) == RP_REPLY_LEN);   // left = clockwise = +step
    CHECK(reply[0] == RP_RSP_LEFT_DONE && reply[1] == clamp(SERVO_START_DEG + SERVO_STEP_DEG));
    CHECK(send1(&r, RP_CMD_RELEASE_RIGHT, reply) == RP_REPLY_LEN);  // right = counter-clockwise = -step
    CHECK(reply[0] == RP_RSP_RIGHT_DONE && reply[1] == SERVO_START_DEG);

    run_to_end(&r, RP_CMD_RELEASE_LEFT, +SERVO_STEP_DEG, RP_RSP_LEFT_DONE, RP_RSP_LEFT_LIMIT, SERVO_MAX_DEG);
    run_to_end(&r, RP_CMD_RELEASE_RIGHT, -SERVO_STEP_DEG, RP_RSP_RIGHT_DONE, RP_RSP_RIGHT_LIMIT, SERVO_MIN_DEG);

    // Every answer's position byte must stay out of the reply code range.
    CHECK(r.position_deg <= RP_POS_MAX);
}

static void test_ignored_packets(void) {
    printf("packets that must be ignored\n");
    receiver_t r;
    receiver_init(&r);
    uint8_t reply[RP_REPLY_LEN] = {0, 0};

    static const uint8_t two_lefts[]   = {RP_CMD_RELEASE_LEFT, RP_CMD_RELEASE_LEFT};
    static const uint8_t old_pingpong[] = {0x01, 0x00, 0x00, 0x00};  // test_pico / test_pi3 radio test
    static const uint8_t e32_query[]    = {0xC1, 0xC1, 0xC1};        // test_pico/test_pi3 step [3]
    static const uint8_t text[]         = "Booting Linux... RELEASE LEFT";
    static const uint8_t junk1[]        = {0x00};
    static const uint8_t junk2[]        = {'L'};
    static const uint8_t junk3[]        = {0xD0};                    // one bit away from nothing valid
    static const uint8_t replies[]      = {RP_RSP_LEFT_DONE};        // our own reply code echoed back

    struct { const uint8_t *data; int len; } cases[] = {
        {two_lefts, sizeof two_lefts}, {old_pingpong, sizeof old_pingpong}, {e32_query, sizeof e32_query},
        {text, (int)sizeof text - 1},  {junk1, 1}, {junk2, 1}, {junk3, 1}, {replies, 1}, {two_lefts, 0},
    };
    const int n = (int)(sizeof cases / sizeof cases[0]);
    for (int i = 0; i < n; i++) {
        CHECK(receiver_handle_packet(&r, cases[i].data, cases[i].len, reply) == 0);
    }
    CHECK(r.position_deg == SERVO_START_DEG && r.moves == 0);
    CHECK(r.packets_ignored == (uint32_t)n);

    // Every single byte other than the three commands is ignored.
    for (int b = 0; b < 256; b++) {
        const uint8_t byte = (uint8_t)b;
        const int len = receiver_handle_packet(&r, &byte, 1, reply);
        CHECK((len != 0) == (b == RP_CMD_PING || b == RP_CMD_RELEASE_LEFT || b == RP_CMD_RELEASE_RIGHT));
    }
}

static void test_spin(void) {
    printf("servo spin pulses and times (%s)\n", SERVO_CW_IS_LONGER_PULSE ? "clockwise = longer pulse" : "clockwise = shorter pulse");
    const servo_cal_t cal = SERVO_CAL_DEFAULT;
    const int sign = SERVO_CW_IS_LONGER_PULSE ? 1 : -1;  // pulse change for clockwise

    // Pulses: neutral stops, +-spin turns, only the sign of dir counts.
    CHECK(servo_spin_pulse_us(&cal, 0) == SERVO_NEUTRAL_US);
    CHECK(servo_spin_pulse_us(&cal, +1) == SERVO_NEUTRAL_US + sign * SERVO_SPIN_US);
    CHECK(servo_spin_pulse_us(&cal, -1) == SERVO_NEUTRAL_US - sign * SERVO_SPIN_US);
    CHECK(servo_spin_pulse_us(&cal, +SERVO_STEP_DEG) == servo_spin_pulse_us(&cal, +1));
    CHECK(servo_spin_pulse_us(&cal, -360) == servo_spin_pulse_us(&cal, -1));

#if SERVO_NEUTRAL_US == 1500 && SERVO_SPIN_US == 200 && !SERVO_CW_IS_LONGER_PULSE
    CHECK(servo_spin_pulse_us(&cal, +1) == 1300);  // clockwise = shorter
    CHECK(servo_spin_pulse_us(&cal, -1) == 1700);
#endif

    // Pulses never leave 500..2500 us, even with an extreme calibration.
    const servo_cal_t wide = {2400, 300, 1000};
    CHECK(servo_spin_pulse_us(&wide, sign) == 2500);
    CHECK(servo_spin_pulse_us(&wide, -sign) == 2100);
    const servo_cal_t low = {600, 300, 1000};
    CHECK(servo_spin_pulse_us(&low, -sign) == 500);

    // Times: N degrees = N/360 of a full turn, rounded; the sign doesn't count.
    CHECK(servo_spin_ms(&cal, 0) == 0);
    CHECK(servo_spin_ms(&cal, 360) == SERVO_MS_PER_TURN);
    CHECK(servo_spin_ms(&cal, -360) == SERVO_MS_PER_TURN);
    CHECK(servo_spin_ms(&cal, 1) >= 1);
    CHECK(abs((int)servo_spin_ms(&cal, 180) - SERVO_MS_PER_TURN / 2) <= 1);
    CHECK(abs((int)servo_spin_ms(&cal, SERVO_STEP_DEG) - SERVO_MS_PER_TURN * SERVO_STEP_DEG / 360) <= 1);
    CHECK(servo_spin_ms(&cal, SERVO_STEP_DEG) == servo_spin_ms(&cal, -SERVO_STEP_DEG));
#if SERVO_MS_PER_TURN == 2000
    CHECK(servo_spin_ms(&cal, 45) == 250);
    CHECK(servo_spin_ms(&cal, 90) == 500);
#endif
    const servo_cal_t odd = {1500, 200, 1837};
    CHECK(servo_spin_ms(&odd, 45) == 230);  // 229.6 rounded
    CHECK(servo_spin_ms(&odd, 360) == 1837);
}

int main(void) {
    test_ping();
    test_release();
    test_ignored_packets();
    test_spin();
    printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
