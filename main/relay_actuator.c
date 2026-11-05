/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "relay_actuator.h"
#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

#ifndef CONFIG_CO2_RELAY_GPIO
#define CONFIG_CO2_RELAY_GPIO 4
#endif
#ifndef CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC
#define CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC 30
#endif

/* Settle delay in microseconds before sampling physical pad readback */
#define RELAY_IO_SETTLE_US            10U
/* Duration of the runtime dark-pulse stuck-high test (15 us << 3000 us relay dropout) */
#define RELAY_DARK_PULSE_US           15U

/* Complementary shadow magic patterns (IEC 60730-1 Table H.1 Comp 4.2 / H.2.19.4.2) */
#define RELAY_SHADOW_ENERGIZED_TRUE   0xA55AA55AU
#define RELAY_SHADOW_ENERGIZED_FALSE  0x5AA55AA5U

static const char *TAG = "relay_io";

static portMUX_TYPE s_relay_FromISR_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_initialized = false;
static bool s_commanded_energized = false;
static uint32_t s_commanded_shadow = RELAY_SHADOW_ENERGIZED_FALSE;
static bool s_selftest_passed = false;
static bool s_last_readback_ok = false;
static bool s_dark_pulse_fault = false;
static uint32_t s_dark_pulse_count = 0;
static int64_t s_last_dark_pulse_us = 0;

static inline void set_commanded_state_with_shadow(bool energized)
{
    s_commanded_energized = energized;
    s_commanded_shadow = energized ? RELAY_SHADOW_ENERGIZED_TRUE : RELAY_SHADOW_ENERGIZED_FALSE;
}

static inline bool verify_commanded_shadow(void)
{
    uint32_t expected = s_commanded_energized
                        ? RELAY_SHADOW_ENERGIZED_TRUE
                        : RELAY_SHADOW_ENERGIZED_FALSE;
    return (s_commanded_shadow == expected);
}

esp_err_t relay_actuator_init(void)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    /* Drive output latch LOW before enabling output driver to prevent any boot glitch */
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pin),
        /* INPUT_OUTPUT enables both the output driver and the input pad receiver
         * so gpio_get_level() reads the actual physical pad voltage (IEC 60730 H.2.18.12). */
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure Relay GPIO%d: %d", (int)pin, err);
        return err;
    }

    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    esp_rom_delay_us(RELAY_IO_SETTLE_US);

    set_commanded_state_with_shadow(false);
    s_initialized = true;
    s_dark_pulse_fault = false;
    s_dark_pulse_count = 0;
    s_last_dark_pulse_us = esp_timer_get_time();
    s_last_readback_ok = (gpio_get_level(pin) == 0);

    ESP_LOGI(TAG, "Initialized fail-safe relay on GPIO%d (state=DE-ENERGIZED/LOW, readback=%s)",
             (int)pin, s_last_readback_ok ? "OK" : "FAULT");

    return s_last_readback_ok ? ESP_OK : ESP_FAIL;
}

esp_err_t relay_actuator_self_test(void)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Ensure output is commanded LOW (safe de-energized state) and verify the
     * physical pad is not stuck-at-high / shorted to VDD. We do not pulse HIGH
     * here so the external safety relay contacts never chatter during boot. */
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    set_commanded_state_with_shadow(false);
    esp_rom_delay_us(RELAY_IO_SETTLE_US);

    int level = gpio_get_level(pin);
    if (level != 0) {
        s_selftest_passed = false;
        s_last_readback_ok = false;
        ESP_LOGE(TAG, "Post-boot I/O self-test FAILED: GPIO%d stuck HIGH (read=%d, expected=0)",
                 (int)pin, level);
        return ESP_FAIL;
    }

    s_selftest_passed = true;
    s_last_readback_ok = true;
    ESP_LOGI(TAG, "Post-boot I/O self-test: PASS (GPIO%d verified LOW / de-energized)", (int)pin);
    return ESP_OK;
}

esp_err_t relay_actuator_set_energized(bool energize)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int target_level = energize ? 1 : 0;
    esp_err_t err = gpio_set_level(pin, (uint32_t)target_level);
    if (err != ESP_OK) {
        s_last_readback_ok = false;
        return err;
    }

    set_commanded_state_with_shadow(energize);
    s_last_dark_pulse_us = esp_timer_get_time();
    esp_rom_delay_us(RELAY_IO_SETTLE_US);

    if (!relay_actuator_verify_readback(NULL)) {
        return ESP_FAIL;
    }

    return ESP_OK;
}

void relay_actuator_force_safe_state(void)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    (void)gpio_set_level(pin, 0);
    set_commanded_state_with_shadow(false);
    esp_rom_delay_us(RELAY_IO_SETTLE_US);
    ESP_LOGW(TAG, "Relay forced to SAFE STATE (GPIO%d = LOW / de-energized)", (int)pin);
}

/*
 * Runtime 15 us Dark-Pulse Stuck-High Diagnostic
 * (IEC 60730-1 Table H.1 Component 7.1, Clause H.2.16.7 / [PROD-GAP-4] / SR-13):
 *
 * While GPIO4 is energized (HIGH), briefly pulse GPIO4 LOW for 15 us inside a
 * critical section, verify the physical pad reaches 0 (proving GPIO4 is not
 * externally shorted to 3.3V VDD), and immediately restore HIGH. Because
 * 15 us is >200x shorter than mechanical relay armature release time (3-10 ms),
 * the physical relay contacts remain closed without any chatter.
 */
static bool relay_actuator_run_dark_pulse_test(gpio_num_t pin)
{
    portENTER_CRITICAL(&s_relay_FromISR_mux);
    (void)gpio_set_level(pin, 0);
    esp_rom_delay_us(RELAY_DARK_PULSE_US);
    int low_readback = gpio_get_level(pin);
    (void)gpio_set_level(pin, 1);
    portEXIT_CRITICAL(&s_relay_FromISR_mux);

    esp_rom_delay_us(RELAY_IO_SETTLE_US);
    int high_restore = gpio_get_level(pin);
    s_dark_pulse_count++;

    if (low_readback != 0 || high_restore != 1) {
        s_dark_pulse_fault = true;
        s_selftest_passed = false;
        ESP_LOGE(TAG, "Runtime 15us dark-pulse test FAILED on GPIO%d (low_read=%d, high_restore=%d) -> Stuck-HIGH short to VDD detected!",
                 (int)pin, low_readback, high_restore);
        return false;
    }

    return true;
}

bool relay_actuator_verify_readback(relay_actuator_status_t *status_out)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    if (!verify_commanded_shadow()) {
        ESP_LOGE(TAG, "Relay state shadow corruption detected! Forcing safe state.");
        relay_actuator_force_safe_state();
        s_last_readback_ok = false;
        return false;
    }

    int64_t now_us = esp_timer_get_time();

    /* Periodic 15 us dark-pulse check while energized (PROD-GAP-4 / SR-13) */
    if (s_initialized && s_commanded_energized && !s_dark_pulse_fault) {
        int64_t pulse_period_us = (int64_t)CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC * 1000000LL;
        if ((now_us - s_last_dark_pulse_us) >= pulse_period_us) {
            s_last_dark_pulse_us = now_us;
            (void)relay_actuator_run_dark_pulse_test(pin);
        }
    }

    int expected_level = s_commanded_energized ? 1 : 0;
    int actual_level = gpio_get_level(pin);
    bool ok = s_initialized && !s_dark_pulse_fault && (actual_level == expected_level);

    s_last_readback_ok = ok;

    if (status_out != NULL) {
        status_out->gpio_num = (int)pin;
        status_out->commanded_energized = s_commanded_energized;
        status_out->actual_pin_level = actual_level;
        status_out->readback_ok = ok;
        status_out->selftest_passed = s_selftest_passed;
        status_out->dark_pulse_count = s_dark_pulse_count;
    }

    if (!ok) {
        ESP_LOGE(TAG, "Digital I/O readback FAULT on GPIO%d: commanded=%d (%s), actual=%d, dark_pulse_fault=%d!",
                 (int)pin, expected_level,
                 s_commanded_energized ? "ENERGIZED" : "DE-ENERGIZED",
                 actual_level, (int)s_dark_pulse_fault);
    }

    return ok;
}
