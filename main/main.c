/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Iteration 3: ShuttleBoard-BME690 Environmental & eCO2 Sensor with Plausibility Checks
 *
 * Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo
 * Target: ESP-SensairShuttle (ESP32-C5)
 *
 * This module:
 *  1. Initializes the fail-safe relay on GPIO4 in the de-energized (LOW) safe
 *     state immediately at boot before LP companion startup.
 *  2. Boots the LP-core Safety Companion and starts the HP-core Host Diagnostic
 *     Agent (HDA).
 *  3. Verifies all Post-Boot LP BIST checks, GPIO4 Digital I/O self-test, and
 *     ShuttleBoard-BME690 sensor initialization (I2C 0x76, chip_id 0x61) pass.
 *  4. Verifies initial Runtime LP BIST loops and HP catalog audits (CPU, CSR, RAM)
 *     pass before energizing the fail-safe relay (GPIO4 = HIGH).
 *  5. Runs the continuous supervision loop verifying Runtime LP BIST, HP catalog
 *     audits, non-blocking BME690 environmental/eCO2 sampling with IEC 60730
 *     plausibility checks, and physical GPIO4 pad readback before emitting
 *     alive checkpoints (bist_hd_checkpoint_reached()).
 */

#include <stdio.h>
#include <stdbool.h>
#include <inttypes.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "sdkconfig.h"
#include "ulp_lp_core.h"
#include "lp_core_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bist_hd_agent.h"
#include "bist_hd_protocol.h"
#include "relay_actuator.h"
#include "co2_sensor.h"

static const char *TAG = "co2_safety";

#define MAILBOX_TIMEOUT_MS         10000
#define INITIAL_VERIFICATION_LOOPS 10
#define SUPERVISION_LOG_EVERY_N    50

extern const uint8_t ulp_co2_safety_bin_start[] asm("_binary_ulp_co2_safety_bin_start");
extern const uint8_t ulp_co2_safety_bin_end[]   asm("_binary_ulp_co2_safety_bin_end");

static void lp_uart_init(void)
{
    lp_core_uart_cfg_t cfg = LP_CORE_UART_DEFAULT_CONFIG();

    /* On ESP32-C5/C6, LP_CORE_UART_DEFAULT_CONFIG() assigns:
     *   TX  = GPIO5 (used on ESP-SensairShuttle for BSP_LCD_EN / PWR_CTRL)
     *   RX  = GPIO4 (used on ESP-SensairShuttle for Fail-Safe Relay Actuator!)
     * Disable LP UART pin routing (-1) so rtc_gpio_init() does not hijack
     * GPIO4 or GPIO5 away from the HP GPIO matrix. */
    cfg.uart_pin_cfg.tx_io_num  = GPIO_NUM_NC;
    cfg.uart_pin_cfg.rx_io_num  = GPIO_NUM_NC;
    cfg.uart_pin_cfg.rts_io_num = GPIO_NUM_NC;
    cfg.uart_pin_cfg.cts_io_num = GPIO_NUM_NC;

    ESP_ERROR_CHECK(lp_core_uart_init(&cfg));
    ESP_LOGI(TAG, "LP UART clock/HAL initialized (GPIO4/GPIO5 pins preserved for HP Relay & LCD)");
}

static void lp_core_init(void)
{
    ulp_lp_core_cfg_t cfg = {
        .wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_HP_CPU,
    };

    ESP_ERROR_CHECK(ulp_lp_core_load_binary(ulp_co2_safety_bin_start,
                                            (ulp_co2_safety_bin_end - ulp_co2_safety_bin_start)));
    ESP_ERROR_CHECK(ulp_lp_core_run(&cfg));

    ESP_LOGI(TAG, "LP Safety Companion loaded and running");
}

static bool verify_postboot_bist(uint32_t result)
{
    bool cpu_reg = (result & BIST_HD_BIT_CPU_REG) != 0;
    bool cpu_csr = (result & BIST_HD_BIT_CPU_CSR) != 0;
    bool ram_x   = (result & BIST_HD_BIT_RAM_X) != 0;
    bool abraham = (result & BIST_HD_BIT_ABRAHAM) != 0;
    bool flash   = (result & BIST_HD_BIT_FLASH) != 0;
    bool all_ok  = (result & BIST_HD_POSTBOOT_ALL_PASS) == BIST_HD_POSTBOOT_ALL_PASS;

    ESP_LOGI(TAG, "=== Post-Boot LP BIST Results (%08" PRIx32 "h) ===", result);
    ESP_LOGI(TAG, "  CPU_REG   : %s", cpu_reg ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  CPU_CSR   : %s", cpu_csr ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  RAM_MARCH_X: %s", ram_x   ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  RAM_ABRAHAM: %s", abraham ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  FLASH_CRC : %s", flash   ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "Post-boot BIST: %s", all_ok ? "PASS" : "FAIL");

    return all_ok;
}

static bool check_hp_audits(bool log_results)
{
    bist_hd_audit_result_t cpu_audit = {0};
    bist_hd_audit_result_t csr_audit = {0};
    bist_hd_audit_result_t ram_audit = {0};

    bool cpu_ok = (bist_hd_agent_audit_get(BIST_HD_AUDIT_CPU, &cpu_audit) == 0) &&
                  (cpu_audit.valid != 0) && (cpu_audit.status == BIST_HD_STATUS_OK);
    bool csr_ok = (bist_hd_agent_audit_get(BIST_HD_AUDIT_CSR, &csr_audit) == 0) &&
                  (csr_audit.valid != 0) && (csr_audit.status == BIST_HD_STATUS_OK);
    bool ram_ok = (bist_hd_agent_audit_get(BIST_HD_AUDIT_RAM, &ram_audit) == 0) &&
                  (ram_audit.valid != 0) && (ram_audit.status == BIST_HD_STATUS_OK);

    bool all_ok = cpu_ok && csr_ok && ram_ok;

    if (log_results) {
        ESP_LOGI(TAG, "HP Audits (CPU/CSR/RAM): %s [CPU=%s (%" PRIu32 "ms), CSR=%s (%" PRIu32 "ms), RAM=%s (%" PRIu32 "ms)]",
                 all_ok ? "PASS" : "FAIL",
                 cpu_ok ? "PASS" : "FAIL", cpu_audit.duration_ms,
                 csr_ok ? "PASS" : "FAIL", csr_audit.duration_ms,
                 ram_ok ? "PASS" : "FAIL", ram_audit.duration_ms);
    }

    return all_ok;
}

static void log_runtime_bist(uint32_t loop_idx, uint32_t status, const relay_actuator_status_t *relay_st)
{
    bool all_ok = (status & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS;

    ESP_LOGI(TAG, "[Loop %" PRIu32 "] Runtime BIST: %s (mask=%08" PRIx32 "h CPU=%s CSR=%s MARCH_A=%s ABRAHAM=%s STACK=%s) | Relay[GPIO%d]=%s (readback=%d, relay_readback: %s)",
             loop_idx,
             all_ok ? "PASS" : "FAIL",
             status,
             (status & BIST_HD_BIT_CPU_REG) ? "OK" : "ERR",
             (status & BIST_HD_BIT_CPU_CSR) ? "OK" : "ERR",
             (status & BIST_HD_BIT_RAM_A)   ? "OK" : "ERR",
             (status & BIST_HD_BIT_ABRAHAM) ? "OK" : "ERR",
             (status & BIST_HD_BIT_STACK)   ? "OK" : "ERR",
             relay_st->gpio_num,
             relay_st->commanded_energized ? "ENERGIZED" : "DE-ENERGIZED",
             relay_st->actual_pin_level,
             relay_st->readback_ok ? "PASS" : "FAIL");
}

static void log_sensor_reading(const co2_sensor_reading_t *sensor)
{
    ESP_LOGI(TAG, "[BME690 #%" PRIu32 "] eCO2=%" PRIu16 " ppm (IAQ=%" PRIu16 ") | T=%.2f C | RH=%.1f %% | P=%.1f hPa | Gas=%.0f Ohm (base=%.0f) | plausibility: %s (fault=0x%02" PRIx32 ")",
             sensor->sample_count,
             sensor->eco2_ppm,
             sensor->iaq_index,
             sensor->temperature_c,
             sensor->humidity_rh,
             sensor->pressure_hpa,
             sensor->gas_resistance_ohm,
             sensor->gas_baseline_ohm,
             sensor->plausible ? "PASS" : "FAIL",
             sensor->fault_mask);
}

void app_main(void)
{
    uint32_t status = 0;
    int err;

    /* 0. Immediately place Relay Actuator in De-Energized (LOW) Safe State */
    if (relay_actuator_init() != ESP_OK) {
        ESP_LOGE(TAG, "Relay GPIO initialization fault! Halting in safe state.");
        relay_actuator_force_safe_state();
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "==========================================================");
    ESP_LOGI(TAG, " ESP-SensairShuttle IEC 60730 CO2 Safety Demo - Iteration 3");
    ESP_LOGI(TAG, "==========================================================");

    /* 1. Boot LP Safety Companion & Start Host Diagnostic Agent */
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_causes();
    if (cause != ESP_SLEEP_WAKEUP_ULP) {
        ESP_LOGI(TAG, "Cold boot / non-ULP wakeup (cause=%d), starting LP companion", cause);
        lp_uart_init();
        lp_core_init();
    }

    /* Allow the LP core to initialize the software mailbox before handshake */
    vTaskDelay(pdMS_TO_TICKS(100));

    err = bist_hd_agent_start();
    if (err != 0) {
        ESP_LOGE(TAG, "Failed to start Host Diagnostic Agent: %d", err);
        relay_actuator_force_safe_state();
        return;
    }
    ESP_LOGI(TAG, "Host Diagnostic Agent started (AGENT_READY sent)");

    /* 2. Post-Boot BIST Gate (Must pass before initializing application peripherals) */
    err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_POSTBOOT, MAILBOX_TIMEOUT_MS);
    if (err != 0) {
        ESP_LOGE(TAG, "Post-boot BIST: TIMEOUT waiting for LP companion");
        relay_actuator_force_safe_state();
        return;
    }
    if (!verify_postboot_bist(status)) {
        ESP_LOGE(TAG, "Post-boot BIST failed! Keeping relay de-energized.");
        relay_actuator_force_safe_state();
        return;
    }

    /* 3. Post-Boot Digital I/O Self-Test & ShuttleBoard-BME690 Sensor Initialization */
    if (relay_actuator_self_test() != ESP_OK) {
        ESP_LOGE(TAG, "Relay Digital I/O self-test failed! Keeping relay de-energized.");
        relay_actuator_force_safe_state();
        return;
    }

    if (co2_sensor_init() != ESP_OK) {
        ESP_LOGE(TAG, "SENSOR_FAULT: ShuttleBoard-BME690 initialization failed! Keeping relay de-energized.");
        relay_actuator_force_safe_state();
        return;
    }

    /* 4. Initial Runtime BIST, I/O Readback & Host Audit Verification */
    uint32_t loop_count = 0;
    relay_actuator_status_t relay_st = {0};
    co2_sensor_reading_t sensor_st = {0};

    for (int i = 1; i <= INITIAL_VERIFICATION_LOOPS; i++) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err != 0) {
            ESP_LOGE(TAG, "Runtime BIST timeout on loop %d", i);
            relay_actuator_force_safe_state();
            return;
        }
        loop_count++;

        bool io_ok = relay_actuator_verify_readback(&relay_st);
        bool lp_ok = (status & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS;
        bool sensor_ok = (co2_sensor_service(&sensor_st) == ESP_OK);

        if (!io_ok || !lp_ok || !sensor_ok) {
            log_runtime_bist(loop_count, status, &relay_st);
            ESP_LOGE(TAG, "Safety check failed during initial verification (lp=%d io=%d sensor=%d)! Withholding checkpoint.",
                     lp_ok, io_ok, sensor_ok);
            relay_actuator_force_safe_state();
            return;
        }

        bist_hd_checkpoint_reached();

        log_runtime_bist(loop_count, status, &relay_st);
        if (sensor_st.sample_updated) {
            log_sensor_reading(&sensor_st);
        }
    }

    if (!check_hp_audits(true)) {
        ESP_LOGE(TAG, "Initial HP catalog audits failed! Keeping relay de-energized.");
        relay_actuator_force_safe_state();
        return;
    }

    /* All Post-Boot BIST, Initial Runtime BIST, HP Catalog Audits, I/O Self-Test,
     * and Sensor Init passed -> Energize Fail-Safe Relay (Normal State). */
    if (relay_actuator_set_energized(true) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to energize relay (readback mismatch on GPIO)! Entering safe state.");
        relay_actuator_force_safe_state();
        return;
    }
    ESP_LOGI(TAG, "Fail-Safe Relay ENERGIZED (GPIO HIGH) - Normal Operation Permitted");

    ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());

    /* 5. Continuous Supervision & Environmental Sensing Loop */
    while (1) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err == 0) {
            loop_count++;
            bool io_ok = relay_actuator_verify_readback(&relay_st);
            bool lp_ok = (status & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS;
            bool sensor_ok = (co2_sensor_service(&sensor_st) == ESP_OK);
            bool should_log = (loop_count % SUPERVISION_LOG_EVERY_N) == 0;
            bool hp_ok = check_hp_audits(should_log);

            if (io_ok && lp_ok && hp_ok && sensor_ok) {
                bist_hd_checkpoint_reached();
            } else {
                relay_actuator_force_safe_state();
                log_runtime_bist(loop_count, status, &relay_st);
                ESP_LOGE(TAG, "Safety invariant violated (lp=%d hp=%d io=%d sensor=%d fault=0x%02" PRIx32 ")! De-energizing relay and withholding checkpoint.",
                         lp_ok, hp_ok, io_ok, sensor_ok, sensor_st.fault_mask);
            }

            if (sensor_st.sample_updated) {
                log_sensor_reading(&sensor_st);
            }
            if (should_log) {
                log_runtime_bist(loop_count, status, &relay_st);
            }
        } else {
            ESP_LOGE(TAG, "Runtime BIST status timeout! Forcing relay safe state.");
            relay_actuator_force_safe_state();
        }
    }
}
