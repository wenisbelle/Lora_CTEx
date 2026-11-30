// test_servo_pico.c - turns the MG995 360 servo clockwise, then counter-clockwise, forever.
//
// No E32 needed. Change TURN_DEG below to change how far each move turns.
//
// Wiring:
//   Servo orange (signal) <- GP15 (physical pin 20)
//   Servo red    (+)      <- battery + (5 V)
//   Servo brown  (-)      -> battery -  AND  a Pico GND pin (physical pin 18 or 23 are close to GP15)
//   Pico powered from USB. Don't connect the battery + to the Pico.
//
// A 360 servo can't go to an angle: a turn is "spin for a time, then stop", using the same
// code and the same SERVO_SETTINGS (CMakeLists.txt) as lora_receiver.
// USB serial (any baud) prints each move. The on-board LED is on while the servo spins.

#include <stdio.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#include "receiver_logic.h"

#define TURN_DEG            60      // how far each move turns, in degrees: change this
#define HOLD_MS             1500    // pause after each move

#define PIN_SERVO           15
#define SERVO_PERIOD_US     20000   // 50 Hz

static const servo_cal_t g_cal = SERVO_CAL_DEFAULT;

static void led_set(bool on) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_put(PICO_DEFAULT_LED_PIN, on);
#else
    (void)on;  // boards like the Pico W have no plain GPIO LED
#endif
}

// 50 Hz PWM with 1 us per counter tick, so the level is the pulse width in us. 0 = no pulses.
static void servo_init(void) {
    const uint slice = pwm_gpio_to_slice_num(PIN_SERVO);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&cfg, SERVO_PERIOD_US - 1);
    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(PIN_SERVO, 0);  // no pulses: the servo stays still
    gpio_set_function(PIN_SERVO, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

// Spins delta_deg (> 0 clockwise), then neutral pulse, then no pulses, like lora_receiver.
static void turn(int delta_deg, const char *what) {
    const uint32_t ms = servo_spin_ms(&g_cal, delta_deg);
    const uint16_t us = servo_spin_pulse_us(&g_cal, delta_deg);
    printf("%-18s %d deg: pulse %u us for %lu ms\n", what, delta_deg, (unsigned)us, (unsigned long)ms);

    led_set(true);
    pwm_set_gpio_level(PIN_SERVO, us);
    sleep_ms(ms);
    pwm_set_gpio_level(PIN_SERVO, servo_spin_pulse_us(&g_cal, 0));
    led_set(false);
    sleep_ms(SERVO_STOP_MS);
    pwm_set_gpio_level(PIN_SERVO, 0);
}

int main(void) {
    stdio_init_all();
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif

    servo_init();
    sleep_ms(2000);  // time to open the serial monitor

    printf("\n--- test_servo_pico: MG995 360 on GP15, %d deg each way ---\n", TURN_DEG);

    while (true) {
        turn(+TURN_DEG, "clockwise");
        sleep_ms(HOLD_MS);
        turn(-TURN_DEG, "counter-clockwise");
        sleep_ms(HOLD_MS);
        turn(-TURN_DEG, "counter-clockwise");
        sleep_ms(HOLD_MS);
        turn(+TURN_DEG, "clockwise");
        sleep_ms(HOLD_MS);
    }
}
