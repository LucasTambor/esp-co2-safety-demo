/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "relay_actuator.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "sdkconfig.h"

#ifndef CONFIG_CO2_RELAY_GPIO
#define CONFIG_CO2_RELAY_GPIO 4
#endif

/* Settle delay in microseconds before sampling physical pad readback */
#define RELAY_IO_SETTLE_US 10U

static const char *TAG = "relay_io";

static bool s_initialized = false;
static bool s_commanded_energized = false;
static bool s_selftest_passed = false;
static bool s_last_readback_ok = false;

esp_err_t relay_actuator_init(void)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;

    /* Drive output latch LOW before enabling output driver to prevent any boot glitch */
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pin),
        /* INPUT_OUTPUT enables both the output driver and the input pad receiver
         * so gpio_get_level() reads the actual physical pad voltage (IEC 60730 H.2.16.7). */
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

    s_commanded_energized = false;
    s_initialized = true;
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
    s_commanded_energized = false;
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

    s_commanded_energized = energize;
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
    s_commanded_energized = false;
    esp_rom_delay_us(RELAY_IO_SETTLE_US);
    ESP_LOGW(TAG, "Relay forced to SAFE STATE (GPIO%d = LOW / de-energized)", (int)pin);
}

bool relay_actuator_verify_readback(relay_actuator_status_t *status_out)
{
    const gpio_num_t pin = (gpio_num_t)CONFIG_CO2_RELAY_GPIO;
    int expected_level = s_commanded_energized ? 1 : 0;
    int actual_level = gpio_get_level(pin);
    bool ok = s_initialized && (actual_level == expected_level);

    s_last_readback_ok = ok;

    if (status_out != NULL) {
        status_out->gpio_num = (int)pin;
        status_out->commanded_energized = s_commanded_energized;
        status_out->actual_pin_level = actual_level;
        status_out->readback_ok = ok;
        status_out->selftest_passed = s_selftest_passed;
    }

    if (!ok) {
        ESP_LOGE(TAG, "Digital I/O readback FAULT on GPIO%d: commanded=%d (%s), actual=%d!",
                 (int)pin, expected_level,
                 s_commanded_energized ? "ENERGIZED" : "DE-ENERGIZED",
                 actual_level);
    }

    return ok;
}
