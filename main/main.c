/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ESP-SensairShuttle LCD Dashboard & Complete
 * IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo
 *
 * Target: ESP-SensairShuttle (ESP32-C5)
 *
 * Domain Separation:
 *  - LP Safety Companion (ulp_co2_safety): The sole safety supervisor; judges all
 *    LP BIST, Q&A challenges, HP catalog audits, and checkpoint deadlines, and
 *    owns the LP WDT fail-safe reset decision.
 *  - Host Diagnostic Agent (bist_hd_agent): Background collaborator on HP core.
 *  - Application Controller (app_controller): Supervised QM control loop driving
 *    BME690 sensing, eCO2 hysteresis, GPIO4 relay control, alive checkpoints, and
 *    read-only telemetry collection.
 *  - Industrial HMI Dashboard (ui_dashboard): Renders live eCO2 telemetry, relay
 *    status, LP<->HP mailbox communication counters, and granular per-test
 *    LP/HP BIST status on the 1.83" 240x284 ST7789P3 LCD with on-demand alarm audio.
 */

#include <stdio.h>
#include <stdbool.h>
#include <inttypes.h>
#include "esp_clk_tree.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "app_controller.h"
#include "event_log.h"
#include "iiot_rainmaker.h"
#include "ui_dashboard.h"

static const char *TAG = "co2_safety";

static void configure_ffi_power_management(void)
{
#if CONFIG_PM_ENABLE
    uint32_t xtal_hz = 48000000U;
    if (esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_XTAL,
                                     ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,
                                     &xtal_hz) != ESP_OK || xtal_hz == 0U) {
        xtal_hz = 48000000U;
    }

    /* IEC 60730-1 H.11.12.7 FFI-compliant Dynamic Frequency Scaling:
     * - Scales between 160 MHz active and 48 MHz XTAL idle (disabling PLL in WFI).
     * - light_sleep_enable = false keeps locked silicon PMP CSRs live (never
     *   spilled/restored via DRAM), preserves GPIO4 active output latches, and
     *   avoids PMU_LP_TRIGGER_HP edge-wakeup races during PMU sleep transitions.
     * - esp_pm_impl_isr_hook() automatically acquires ESP_PM_CPU_FREQ_MAX (160 MHz)
     *   before bist_hd_agent audits or GPIO4 15 us dark-pulse critical sections run. */
    esp_pm_config_t pm_cfg = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = (int)(xtal_hz / 1000000U),
        .light_sleep_enable = false,
    };
    esp_err_t pm_err = esp_pm_configure(&pm_cfg);
    if (pm_err == ESP_OK) {
        ESP_LOGI(TAG, "FFI DFS + Tickless WFI active (max=%d MHz, min=%d MHz XTAL, light_sleep=DISABLED)",
                 pm_cfg.max_freq_mhz, pm_cfg.min_freq_mhz);
    } else {
        ESP_LOGW(TAG, "esp_pm_configure warning: %s", esp_err_to_name(pm_err));
    }
#endif
}

static void log_telemetry_summary(const app_telemetry_t *tel)
{
    ESP_LOGI(TAG,
             "[Loop %" PRIu32 " | AppState=%s | MBX=%s (RX=%" PRIu32 " CKPT=%" PRIu32 ")] "
             "LP_BIST=%s (%08" PRIx32 "h) | HP_Audit=%s [CPU=%" PRIu32 "ms CSR=%" PRIu32 "ms RAM=%" PRIu32 "ms] | "
             "Relay[GPIO%d]=%s (rdbk=%d:%s)",
             tel->loop_count,
             app_state_to_str(tel->state),
             lp_link_state_to_str(tel->lp_link_state),
             tel->lp_rx_count,
             tel->ckpt_tx_count,
             tel->lp_bist.runtime_all_pass ? "PASS" : "FAIL",
             tel->lp_bist.runtime_raw_mask,
             tel->hp_audit.all_audits_pass ? "PASS" : "FAIL",
             tel->hp_audit.cpu_duration_ms,
             tel->hp_audit.csr_duration_ms,
             tel->hp_audit.ram_duration_ms,
             tel->relay.gpio_num,
             tel->relay.commanded_energized ? "CLOSED/ENERGIZED" : "OPEN/SAFE",
             tel->relay.actual_pin_level,
             tel->relay.readback_ok ? "OK" : "ERR");
}

static void log_sensor_update(const app_telemetry_t *tel)
{
    ESP_LOGI(TAG,
             "[BME690+BSEC3 #%" PRIu32 " | AppState=%s] eCO2=%" PRIu16 " ppm (Warn=%" PRIu16 " Alarm=%" PRIu16 " Rec<=%" PRIu16 ") | "
             "IAQ=%" PRIu16 " (acc=%u) | TVOC=%" PRIu16 " ppb | T=%.2f C | RH=%.1f %% | P=%.1f hPa | Gas=%.0f Ohm (comp=%.0f) | "
             "Relay=%s | plaus=%s (fault=0x%02" PRIx32 ")",
             tel->sensor.sample_count,
             app_state_to_str(tel->state),
             tel->sensor.eco2_ppm,
             tel->warning_threshold_ppm,
             tel->alarm_threshold_ppm,
             tel->recovery_threshold_ppm,
             tel->sensor.iaq_index,
             (unsigned)tel->sensor.iaq_accuracy,
             tel->sensor.tvoc_ppb,
             tel->sensor.temperature_c,
             tel->sensor.humidity_rh,
             tel->sensor.pressure_hpa,
             tel->sensor.gas_resistance_ohm,
             tel->sensor.gas_baseline_ohm,
             tel->relay.commanded_energized ? "CLOSED(1)" : "OPEN(0)",
             tel->sensor.plausible ? "PASS" : "FAIL",
             tel->sensor.fault_mask);
}

void app_main(void)
{
    app_telemetry_t tel = {0};

    /* Elevate the supervised safety control loop task above background QM
     * tasks (LVGL priority 4, RainMaker init/crypto priority 2) on the
     * single-core ESP32-C5 so CPU-intensive QR rendering or SRP6a/ECDSA math
     * never starves bist_hd_checkpoint_reached(). Because app_controller_step()
     * blocks on the LP_STATUS queue for ~25 ms per cycle, it uses < 1% CPU. */
    vTaskPrioritySet(NULL, 10);

    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "==========================================================");
    ESP_LOGI(TAG, " ESP-SensairShuttle IEC 60730 CO2 Safety Demo");
    ESP_LOGI(TAG, "==========================================================");

    configure_ffi_power_management();

    /* Initialize NVS Flash and 1.83" LCD HMI before starting LP
     * Companion supervision so SPI LCD reset (~150 ms) and NVS initialization
     * do not consume the post-boot checkpoint window. */
    bool nvs_ok = (iiot_nvs_init() == ESP_OK);
    if (!nvs_ok) {
        ESP_LOGW(TAG, "IIoT NVS init warning (continuing in local safety mode)");
    }
    (void)event_log_init(nvs_ok);

    if (ui_dashboard_init() != ESP_OK) {
        ESP_LOGW(TAG, "HMI dashboard init warning (continuing in headless safety mode)");
    }

    if (app_controller_init(&tel) != ESP_OK) {
        event_log_observe(&tel);
        iiot_rainmaker_service(&tel);
        ui_dashboard_update(&tel);
        ESP_LOGE(TAG, "Application Controller init failed (app_fault_mask=0x%04" PRIx32 ", state=%s). Awaiting LP Companion WDT reset...",
                 tel.app_fault_mask, app_state_to_str(tel.state));
        return;
    }

    /* Start Wi-Fi/BLE network stack, ESP RainMaker agent, and BLE
     * provisioning only after app_controller_init() has completed the LP
     * Post-Boot BIST handshake, peripheral self-tests, and initial warmup loops. */
    (void)iiot_rainmaker_start_after_app_init();
    event_log_observe(&tel);
    iiot_rainmaker_service(&tel);
    ui_dashboard_update(&tel);
    log_telemetry_summary(&tel);

    app_state_t prev_state = tel.state;

    while (1) {
        esp_err_t step_err = app_controller_step(&tel);
        event_log_observe(&tel);
        iiot_rainmaker_service(&tel);
        ui_dashboard_update(&tel);

        bool state_changed = (tel.state != prev_state);
        if (state_changed) {
            log_sensor_update(&tel);
            log_telemetry_summary(&tel);
            prev_state = tel.state;
        }

        if (step_err != ESP_OK) {
            ESP_LOGE(TAG, "App peripheral fault active (app_fault_mask=0x%04" PRIx32 ", MBX=%s). Checkpoints withheld; awaiting LP Companion WDT reset...",
                     tel.app_fault_mask, lp_link_state_to_str(tel.lp_link_state));
        }
    }
}
