/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Iteration 1: ESP-BIST LP/HP Supervision Foundation
 *
 * Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo
 * Target: ESP-SensairShuttle (ESP32-C5)
 *
 * This module boots the LP-core Safety Companion, starts the HP-core Host
 * Diagnostic Agent (HDA), verifies all Post-Boot BIST checks pass before
 * permitting normal operation, and runs the periodic supervision loop
 * reporting Runtime LP BIST bitmasks, HP-core catalog audits (CPU, CSR, RAM),
 * and alive checkpoints.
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

    ESP_LOGI(TAG, "=== Post-Boot LP BIST Results (0x%08" PRIx32 ") ===", result);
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

static void log_runtime_bist(uint32_t loop_idx, uint32_t status)
{
    bool all_ok = (status & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS;

    ESP_LOGI(TAG, "[Loop %" PRIu32 "] Runtime BIST: %s (mask=0x%08" PRIx32 " CPU=%s CSR=%s MARCH_A=%s ABRAHAM=%s STACK=%s)",
             loop_idx,
             all_ok ? "PASS" : "FAIL",
             status,
             (status & BIST_HD_BIT_CPU_REG) ? "OK" : "ERR",
             (status & BIST_HD_BIT_CPU_CSR) ? "OK" : "ERR",
             (status & BIST_HD_BIT_RAM_A)   ? "OK" : "ERR",
             (status & BIST_HD_BIT_ABRAHAM) ? "OK" : "ERR",
             (status & BIST_HD_BIT_STACK)   ? "OK" : "ERR");
}

void app_main(void)
{
    uint32_t status = 0;
    int err;

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "==========================================================");
    ESP_LOGI(TAG, " ESP-SensairShuttle IEC 60730 CO2 Safety Demo - Iteration 1");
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
        return;
    }
    ESP_LOGI(TAG, "Host Diagnostic Agent started (AGENT_READY sent)");

    /* 1. Post-Boot BIST Gate */
    err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_POSTBOOT, MAILBOX_TIMEOUT_MS);
    if (err != 0) {
        ESP_LOGE(TAG, "Post-boot BIST: TIMEOUT waiting for LP companion");
        return;
    }
    if (!verify_postboot_bist(status)) {
        ESP_LOGE(TAG, "Post-boot BIST failed! Refusing to enter normal operation.");
        return;
    }

    /* 2. Initial Runtime BIST & Host Audit Verification */
    uint32_t loop_count = 0;
    for (int i = 1; i <= INITIAL_VERIFICATION_LOOPS; i++) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err != 0) {
            ESP_LOGE(TAG, "Runtime BIST timeout on loop %d", i);
            return;
        }
        loop_count++;
        log_runtime_bist(loop_count, status);
        bist_hd_checkpoint_reached();
    }

    (void)check_hp_audits(true);
    ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());

    /* 3. Continuous Supervision Loop */
    while (1) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err == 0) {
            loop_count++;
            bool should_log = (loop_count % SUPERVISION_LOG_EVERY_N) == 0;
            if (should_log) {
                log_runtime_bist(loop_count, status);
                (void)check_hp_audits(true);
            }
            bist_hd_checkpoint_reached();
        } else {
            ESP_LOGE(TAG, "Runtime BIST status timeout!");
        }
    }
}
