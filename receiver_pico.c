// receiver_pico.c - LoRa release receiver: Raspberry Pi Pico + E32 + MG995 360 servo.
//
// Listens for 1-byte commands from the Pi 3 (Transmitter/transmitter_pi3) and turns
// the servo:
//   RELEASE_LEFT  -> 45 deg clockwise
//   RELEASE_RIGHT -> 45 deg counter-clockwise
//   PING          -> nothing, just answers (the Pi's heartbeat)
// Every command is answered with [reply code, servo position], see release_protocol.h.
//
// The MG995 360 (continuous rotation) can't go to an angle, so a turn is "spin for a
// calculated time, then stop" and the position is an estimate, counted from the power-up
// position (center). Check the servo settings with test_servo_pico first.
//
// Wiring:
//   E32 RXD <- GP0 (UART0 TX)      E32 M0  <- GP2
//   E32 TXD -> GP1 (UART0 RX)      E32 M1  <- GP3
//                                  E32 AUX -> GP8
//   MG995 signal (orange) <- GP15
//   MG995 power (red/brown): its own 5-6 V supply, NOT the Pico. GND shared with the Pico.
//
// USB serial (any baud) shows a log. Keys: s = status, v = also log every heartbeat.
// The on-board LED flashes on every command received, so a steady blink every ~2 s
// means the Pi's heartbeat is getting through.

#include <stdio.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#include "receiver_logic.h"
#include "e32_settings.h"

#define UART_ID         uart0
#define BAUD_RATE       9600
#define UART_TX_PIN     0
#define UART_RX_PIN     1

#define PIN_M0          2
#define PIN_M1          3
#define PIN_AUX         8
#define PIN_SERVO       15

#define SERVO_PERIOD_US     20000    // 50 Hz
#define AUX_TIMEOUT_MS      1000
#define PACKET_GAP_US       10000    // 10 ms of silence (~10 bytes at 9600) ends a packet
#define TURNAROUND_MS       20       // pause between receiving and answering
#define LED_FLASH_MS        80

static receiver_t g_rx;
static bool       g_verbose = false;
static bool       g_e32_ok  = false;
static uint8_t    g_settings[E32_SETTINGS_LEN];
static uint32_t   g_pings   = 0;
static uint32_t   g_last_rx_ms = 0;

// ------------------------------------------------------------------ helpers

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static void print_time(void) {
    const uint32_t ms = now_ms();
    printf("[%5lu.%lu s]", (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 100));
}

static void print_hex(const uint8_t *buf, int n) {
    for (int i = 0; i < n; i++) printf(" %02X", buf[i]);
}

static void led_set(bool on) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_put(PICO_DEFAULT_LED_PIN, on);
#else
    (void)on;  // boards like the Pico W have no plain GPIO LED
#endif
}

// ------------------------------------------------------------------ servo (PWM, 360 deg)
//
// A turn: the spin pulse, then, from a timer interrupt (on time even while the main loop
// waits for the radio), the neutral pulse for SERVO_STOP_MS, then no pulses at all.
// With no pulses the servo stays still even if SERVO_NEUTRAL_US is slightly off.

static const servo_cal_t g_cal = SERVO_CAL_DEFAULT;
static volatile uint32_t g_turn_id  = 0;      // the turn the pending timer belongs to
static volatile bool     g_spinning = false;

// 50 Hz PWM with 1 us per counter tick, so the level is the pulse width in us. 0 = no pulses.
static void servo_pulse(uint16_t us) {
    pwm_set_gpio_level(PIN_SERVO, us);
}

static void servo_init(void) {
    const uint slice = pwm_gpio_to_slice_num(PIN_SERVO);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&cfg, SERVO_PERIOD_US - 1);
    pwm_init(slice, &cfg, false);
    servo_pulse(0);  // no pulses: the servo stays where it is
    gpio_set_function(PIN_SERVO, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

// Timer: first call stops the spin (neutral pulse), second call stops the pulses.
static int64_t servo_timer(alarm_id_t id, void *turn) {
    (void)id;
    if ((uint32_t)(uintptr_t)turn != g_turn_id) return 0;  // a newer turn took over
    if (g_spinning) {
        servo_pulse(servo_spin_pulse_us(&g_cal, 0));
        g_spinning = false;
        return (int64_t)SERVO_STOP_MS * 1000;  // call again in SERVO_STOP_MS
    }
    servo_pulse(0);
    return 0;
}

// Starts turning the servo by delta_deg and returns at once; the timer stops it.
// Returns the spin time in ms.
static uint32_t servo_turn(int delta_deg) {
    while (g_spinning) tight_loop_contents();  // let the previous turn finish first

    const uint32_t ms   = servo_spin_ms(&g_cal, delta_deg);
    const uint32_t turn = g_turn_id + 1;
    g_turn_id  = turn;  // from here on, an older timer does nothing
    g_spinning = true;
    servo_pulse(servo_spin_pulse_us(&g_cal, delta_deg));

    if (add_alarm_in_ms(ms, servo_timer, (void *)(uintptr_t)turn, true) < 0) {
        // No free timer (shouldn't happen): do the same here, blocking.
        sleep_ms(ms);
        servo_pulse(servo_spin_pulse_us(&g_cal, 0));
        g_spinning = false;
        sleep_ms(SERVO_STOP_MS);
        servo_pulse(0);
    }
    return ms;
}

// ------------------------------------------------------------------ E32

// Waits until AUX is high (module idle). Returns false on timeout.
static bool wait_aux(uint32_t timeout_ms) {
    const absolute_time_t deadline = make_timeout_time_ms(timeout_ms);
    while (!gpio_get(PIN_AUX)) {
        if (time_reached(deadline)) return false;
        tight_loop_contents();
    }
    sleep_ms(2);
    return true;
}

static void flush_rx(void) {
    while (uart_is_readable(UART_ID)) uart_getc(UART_ID);
}

static void set_mode(int m0, int m1) {
    gpio_put(PIN_M0, m0);
    gpio_put(PIN_M1, m1);
    sleep_ms(50);  // let the module see the change and pull AUX low
    wait_aux(AUX_TIMEOUT_MS);
    flush_rx();
}

// Reads one packet: bytes until PACKET_GAP_US of silence. Stores up to max_len bytes
// and returns how many arrived in total (more than max_len means it was cut).
static int read_packet(uint8_t *buf, int max_len, uint32_t first_byte_timeout_us) {
    int n = 0;
    uint32_t timeout = first_byte_timeout_us;
    while (uart_is_readable_within_us(UART_ID, timeout)) {
        const uint8_t b = (uint8_t)uart_getc(UART_ID);
        if (n < max_len) buf[n] = b;
        n++;
        timeout = PACKET_GAP_US;
    }
    return n;
}

static void e32_init(void) {
    gpio_init(PIN_M0);
    gpio_put(PIN_M0, 0);  // mode 0 (transparent); set the level before enabling the output
    gpio_set_dir(PIN_M0, GPIO_OUT);
    gpio_init(PIN_M1);
    gpio_put(PIN_M1, 0);
    gpio_set_dir(PIN_M1, GPIO_OUT);

    // Pull-up: if the AUX wire is missing, AUX reads "idle" and we just don't wait.
    // (test_pico checks the AUX wire properly, with a pull-down.)
    gpio_init(PIN_AUX);
    gpio_set_dir(PIN_AUX, GPIO_IN);
    gpio_pull_up(PIN_AUX);

    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    gpio_pull_up(UART_RX_PIN);  // keeps RX idle-high if the E32 TXD wire is loose
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(UART_ID, true);
}

// Mode 3 for a moment: reads the module settings, which proves the Pico <-> E32 wiring.
static bool e32_check(void) {
    set_mode(1, 1);
    const uint8_t cmd[3] = {0xC1, 0xC1, 0xC1};
    uart_write_blocking(UART_ID, cmd, sizeof cmd);
    const int n = read_packet(g_settings, E32_SETTINGS_LEN, 1000000);
    set_mode(0, 0);
    return e32_settings_valid(g_settings, n);
}

// ------------------------------------------------------------------ reports

static void print_position(int deg) {
    const int off = deg - RP_POS_CENTER;
    printf("%d deg (", deg);
    if (off == 0)     printf("center");
    else if (off > 0) printf("%d deg CW of center", off);
    else              printf("%d deg CCW of center", -off);
    printf(")");
}

static void print_status(void) {
    char desc[96];
    printf("\n---------- Receiver status ----------\n");
    if (g_e32_ok) {
        e32_describe(g_settings, desc, sizeof desc);
        printf("  E32 (checked at boot): OK, %s\n", desc);
        if (!e32_settings_ok(g_settings))
            printf("  WARNING: these settings won't work (needs 9600 8N1, transparent mode)\n");
    } else {
        printf("  E32 (checked at boot): NO ANSWER in mode 3 - check wiring (run test_pico)\n");
    }
    printf("  Servo     : GP%d, 360 deg, at ", PIN_SERVO);
    print_position(g_rx.position_deg);
    printf(" - estimated, counted from power-up\n");
    printf("  Step      : %d deg (spin %lu ms), travel %d..%d deg\n", SERVO_STEP_DEG,
           (unsigned long)servo_spin_ms(&g_cal, SERVO_STEP_DEG), SERVO_MIN_DEG, SERVO_MAX_DEG);
    printf("  Calibrated: neutral %d us, spin +-%d us, %d ms per turn, CW = %s pulse\n",
           g_cal.neutral_us, g_cal.spin_us, g_cal.ms_per_turn,
           SERVO_CW_IS_LONGER_PULSE ? "longer" : "shorter");
    printf("  Heartbeats: %lu received", (unsigned long)g_pings);
    if (g_last_rx_ms) printf(", last command %.1f s ago", (now_ms() - g_last_rx_ms) / 1000.0);
    printf("\n  Moves     : %lu   Ignored packets: %lu\n",
           (unsigned long)g_rx.moves, (unsigned long)g_rx.packets_ignored);
    printf("  Keys: s = status, v = log heartbeats (%s)\n", g_verbose ? "on" : "off");
    printf("-------------------------------------\n");
}

static const char *command_name(uint8_t b) {
    switch (b) {
    case RP_CMD_RELEASE_LEFT:  return "RELEASE LEFT";
    case RP_CMD_RELEASE_RIGHT: return "RELEASE RIGHT";
    default:                   return "PING";
    }
}

// ------------------------------------------------------------------ main

static void handle_packet(const uint8_t *pkt, int n) {
    uint8_t reply[RP_REPLY_LEN];
    const int before = g_rx.position_deg;
    const int len = receiver_handle_packet(&g_rx, pkt, n, reply);

    if (len == 0) {
        print_time();
        printf(" Ignored %d-byte packet:", n);
        print_hex(pkt, n < 16 ? n : 16);
        printf("%s\n", n > 16 ? " ..." : "");
        return;
    }

    // Move first, then answer: the servo turns while the reply goes out.
    uint32_t spin_ms = 0;
    if (g_rx.position_deg != before) spin_ms = servo_turn(g_rx.position_deg - before);
    g_last_rx_ms = now_ms();
    led_set(true);

    if (!wait_aux(AUX_TIMEOUT_MS)) {
        print_time();
        printf(" Warning: AUX low for %d ms before answering\n", AUX_TIMEOUT_MS);
    }
    sleep_ms(TURNAROUND_MS);
    uart_write_blocking(UART_ID, reply, len);

    const bool is_ping = pkt[0] == RP_CMD_PING;
    if (is_ping) g_pings++;
    if (!is_ping || g_verbose) {
        print_time();
        printf(" RX %02X %s -> ", pkt[0], command_name(pkt[0]));
        if (is_ping) {
            printf("at ");
        } else if (g_rx.position_deg == before) {
            printf("already at the end of travel, stays at ");
        } else {
            printf("moved %d -> ", before);
        }
        print_position(g_rx.position_deg);
        if (spin_ms) printf(", spin %lu ms", (unsigned long)spin_ms);
        printf(", reply");
        print_hex(reply, len);
        printf("\n");
    }
}

int main(void) {
    // Servo first: no pulses, so it doesn't move at power-up.
    servo_init();
    receiver_init(&g_rx);

#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
    led_set(true);

    stdio_init_all();
    e32_init();
    sleep_ms(100);  // E32 power-up
    wait_aux(AUX_TIMEOUT_MS);
    g_e32_ok = e32_check();

    // E32 didn't answer: 2 s of fast blinking, then listen anyway.
    if (!g_e32_ok) {
        for (int i = 0; i < 20; i++) {
            led_set(i & 1);
            sleep_ms(100);
        }
    }
    led_set(false);

    printf("\n--- LoRa release receiver (Pico) ---\n");
    print_status();
    printf("Listening...\n");

    uint32_t led_off_at = 0;
    while (true) {
        if (uart_is_readable(UART_ID)) {
            uint8_t pkt[64];
            // n can be larger than pkt; handle_packet only reads pkt[0..min(n,16)).
            const int n = read_packet(pkt, sizeof pkt, 0);
            if (n > 0) {
                handle_packet(pkt, n);
                led_off_at = now_ms() + LED_FLASH_MS;
            }
        }

        if (led_off_at && (int32_t)(now_ms() - led_off_at) >= 0) {
            led_set(false);
            led_off_at = 0;
        }

        const int c = getchar_timeout_us(0);
        if (c == 's' || c == 'S') {
            print_status();
        } else if (c == 'v' || c == 'V') {
            g_verbose = !g_verbose;
            printf("Heartbeat log %s\n", g_verbose ? "on" : "off");
        }
    }
}
