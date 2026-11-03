/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Iteration 2: Fail-Safe Relay Actuator & Digital I/O Readback Diagnostics
 *
 * Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo
 * Target: ESP-SensairShuttle (ESP32-C5)
 *
 * This module:
 *  1. Initializes the fail-safe relay on GPIO4 in the de-energized (LOW) safe
 *     state immediately at boot before LP companion startup.
 *  2. Boots the LP-core Safety Companion and starts the HP-core Host Diagnostic
 *     Agent (HDA).
 *  3. Verifies all Post-Boot LP BIST checks and the GPIO4 Digital I/O self-test
 *     pass before energizing the relay coil (GPIO4 = HIGH).
 *  4. Runs the continuous supervision loop verifying Runtime LP BIST, HP catalog
 *     audits (CPU, CSR, RAM), and cycle-by-cycle physical GPIO4 pad readback
 *     before emitting alive checkpoints (bist_hd_checkpoint_reached()).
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

static const char *TAG = "co2_safety";

#define MAILBOX_TIMEOUT_MS         10000
#define INITIAL_VERIFICATION_LOOPS 10
#define SUPERVISION_LOG_EVERY_N    50

extern const uint8_t ulp_co2_safety_bin_start[] asm("_binary_ulp_co2_safety_bin_start");
extern const uint8_t ulp_co2_safety_bin_end[]   asm("_binary_ulp_co2_safety_bin_end");

static void lp_uart_init(void)
{
    lp_core_uart_cfg_t cfg = LP_CORE_UART_DEFAULT_CONFIG();

    ESP_ERROR_CHECK(lp_core_uart_init(&cfg));
    ESP_LOGI(TAG, "LP UART initialized");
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
    ESP_LOGI(TAG, " ESP-SensairShuttle IEC 60730 CO2 Safety Demo");
    ESP_LOGI(TAG, "==========================================================");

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

    /* 1. Post-Boot BIST & Digital I/O Self-Test Gate */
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
    if (relay_actuator_self_test() != ESP_OK) {
        ESP_LOGE(TAG, "Relay Digital I/O self-test failed! Keeping relay de-energized.");
        relay_actuator_force_safe_state();
        return;
    }

    /* Post-Boot BIST and I/O checks passed -> Energize Fail-Safe Relay (Normal State) */
    if (relay_actuator_set_energized(true) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to energize relay (readback mismatch on GPIO)! Entering safe state.");
        relay_actuator_force_safe_state();
        return;
    }
    ESP_LOGI(TAG, "Fail-Safe Relay ENERGIZED (GPIO HIGH) - Normal Operation Permitted");

    /* 2. Initial Runtime BIST, I/O Readback & Host Audit Verification */
    uint32_t loop_count = 0;
    relay_actuator_status_t relay_st = {0};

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
        log_runtime_bist(loop_count, status, &relay_st);

        if (!io_ok || !lp_ok) {
            ESP_LOGE(TAG, "Safety check failed during initial verification! Withholding checkpoint.");
            relay_actuator_force_safe_state();
            break;
        }

        bist_hd_checkpoint_reached();
    }

    if (!check_hp_audits(true)) {
        ESP_LOGE(TAG, "Initial HP catalog audits failed! Forcing relay safe state.");
        relay_actuator_force_safe_state();
    }

    ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());

    /* 3. Continuous Supervision Loop */
    while (1) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err == 0) {
            loop_count++;
            bool io_ok = relay_actuator_verify_readback(&relay_st);
            bool lp_ok = (status & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS;
            bool should_log = (loop_count % SUPERVISION_LOG_EVERY_N) == 0;
            bool hp_ok = check_hp_audits(should_log);

            if (should_log || !io_ok || !lp_ok || !hp_ok) {
                log_runtime_bist(loop_count, status, &relay_st);
            }

            if (io_ok && lp_ok && hp_ok) {
                bist_hd_checkpoint_reached();
            } else {
                ESP_LOGE(TAG, "Safety invariant violated (lp=%d hp=%d io=%d)! De-energizing relay and withholding checkpoint.",
                         lp_ok, hp_ok, io_ok);
                relay_actuator_force_safe_state();
                /* Keep loop alive without calling bist_hd_checkpoint_reached() so LP companion
                 * detects the missed checkpoint deadline and triggers an LP WDT hardware reset. */
            }
        } else {
            ESP_LOGE(TAG, "Runtime BIST status timeout! Forcing relay safe state.");
            relay_actuator_force_safe_state();
        }
    }
}
