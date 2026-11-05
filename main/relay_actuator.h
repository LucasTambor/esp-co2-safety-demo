/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Fail-Safe Relay Actuator Driver with IEC 60730-1 Annex H (H.2.16.7)
 * Digital I/O Plausibility & Readback Diagnostics.
 *
 * Hardware Connection (ESP-SensairShuttle External 4-Pin Header):
 *   - Pin 2: GPIO4 (CONFIG_CO2_RELAY_GPIO)
 *   - Pin 3: VDD (3.3V)
 *   - Pin 4: GND
 *
 * Fail-Safe Polarity (De-energize to Trip):
 *   - Energized   (GPIO = HIGH / 1): Normal operation (contacts closed)
 *   - De-energized (GPIO = LOW  / 0): Safe state / Alarm / MCU Reset (contacts open)
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Relay actuator diagnostic and state snapshot.
 */
typedef struct {
    int gpio_num;               /**< Configured GPIO pin number (default GPIO4) */
    bool commanded_energized;   /**< Commanded relay coil state (true = HIGH/energized) */
    int actual_pin_level;       /**< Physical pad level read back via gpio_get_level() */
    bool readback_ok;           /**< true if actual_pin_level & feedback match commanded state */
    bool selftest_passed;       /**< true if post-boot & runtime dark-pulse checks passed */
    uint32_t dark_pulse_count;  /**< Total runtime 15 us dark-pulse tests executed */
} relay_actuator_status_t;

/**
 * @brief Initialize the fail-safe relay GPIO in de-energized (LOW) safe state.
 *
 * Configures the GPIO as GPIO_MODE_INPUT_OUTPUT with internal pull-down enabled
 * so that both output drive and input pad readback paths are active simultaneously
 * (IEC 60730-1 H.2.16.7 Digital I/O plausibility).
 *
 * Must be called immediately at boot before LP companion initialization.
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t relay_actuator_init(void);

/**
 * @brief Execute post-boot Digital I/O plausibility check (IEC 60730-1 H.2.16.7).
 *
 * Verifies that the relay GPIO remains firmly in the de-energized LOW (0) safe
 * state (not shorted to VDD / stuck-at-high) without pulsing the physical relay
 * coil during boot.
 *
 * @return ESP_OK if the pin reads LOW (0) as expected, ESP_FAIL on stuck-high fault
 */
esp_err_t relay_actuator_self_test(void);

/**
 * @brief Command the relay coil state and immediately verify physical pad readback.
 *
 * @param energize true to energize coil (GPIO HIGH / Normal),
 *                 false to de-energize coil (GPIO LOW / Safe State)
 * @return ESP_OK if commanded level was applied and verified by pad readback,
 *         ESP_FAIL if physical pad readback disagrees with commanded state
 */
esp_err_t relay_actuator_set_energized(bool energize);

/**
 * @brief Force the relay into its de-energized safe state (GPIO LOW).
 *
 * Called on any CO2 alarm, sensor fault, I/O readback mismatch, or BIST failure.
 */
void relay_actuator_force_safe_state(void);

/**
 * @brief Verify that the physical GPIO pad voltage matches the commanded state.
 *
 * Must be called on every supervision cycle prior to issuing a Host Diagnostics
 * alive checkpoint (bist_hd_checkpoint_reached()).
 *
 * @param status_out Optional pointer to receive the current actuator status snapshot
 * @return true if physical pin level matches commanded state, false on I/O fault
 */
bool relay_actuator_verify_readback(relay_actuator_status_t *status_out);

#ifdef __cplusplus
}
#endif
