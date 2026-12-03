/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "gsp_sim_bridge.h"
#include "ui_core.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    const char          *line;
    event_log_severity_t sev;
} mock_log_entry_t;

static const mock_log_entry_t kInitialMockLogs[] = {
    { "+00:17:15 CLEAR 612 ppm",   EVENT_LOG_SEV_MUTED },
    { "+00:15:42 ACK 815 ppm",     EVENT_LOG_SEV_MUTED },
    { "+00:14:09 ALARM 1084 ppm",  EVENT_LOG_SEV_ALARM },
    { "+00:13:51 WARN 842 ppm",    EVENT_LOG_SEV_WARN  },
    { "+00:08:20 PARAM W:800 A:1000", EVENT_LOG_SEV_WARN },
    { "+00:00:04 CLEAR 418 ppm",   EVENT_LOG_SEV_MUTED },
    { "+00:00:01 BOOT POWERON",    EVENT_LOG_SEV_MUTED },
    { "11:20:04 REBOOT WIFI RST",  EVENT_LOG_SEV_WARN  },
};
#define INITIAL_MOCK_LOG_COUNT (sizeof(kInitialMockLogs) / sizeof(kInitialMockLogs[0]))

static ui_core_t s_core;
static app_telemetry_t s_tel;
static void *s_tick_timer = NULL;

static void seed_mock_telemetry(app_telemetry_t *tel)
{
    memset(tel, 0, sizeof(*tel));

    tel->state                    = APP_STATE_NORMAL;
    tel->lp_link_state            = LP_LINK_ACTIVE;
    tel->app_fault_mask           = APP_FAULT_NONE;
    tel->alarm_manual_latch_waiting = false;
    tel->fault_injection_active   = false;

    tel->loop_count               = 128U;
    tel->lp_rx_count              = 129U;
    tel->ckpt_tx_count            = 128U;
    tel->last_lp_msg_age_ms       = 0U;

    tel->warning_threshold_ppm    = 800U;
    tel->alarm_threshold_ppm      = 1000U;
    tel->recovery_threshold_ppm   = 850U;

    tel->lp_bist.postboot_received = true;
    tel->lp_bist.postboot_all_pass = true;
    tel->lp_bist.postboot_raw_mask = 0x8000001BU;
    tel->lp_bist.pb_cpu_reg       = true;
    tel->lp_bist.pb_cpu_csr       = true;
    tel->lp_bist.pb_ram_march_x   = true;
    tel->lp_bist.pb_flash_crc     = true;

    tel->lp_bist.runtime_all_pass = true;
    tel->lp_bist.runtime_raw_mask = 0x40000027U;
    tel->lp_bist.rt_cpu_reg       = true;
    tel->lp_bist.rt_cpu_csr       = true;
    tel->lp_bist.rt_ram_march_a   = true;
    tel->lp_bist.rt_stack_canary  = true;

    tel->hp_audit.cpu_valid       = true;
    tel->hp_audit.cpu_pass        = true;
    tel->hp_audit.cpu_duration_ms = 0U;
    tel->hp_audit.csr_valid       = true;
    tel->hp_audit.csr_pass        = true;
    tel->hp_audit.csr_duration_ms = 0U;
    tel->hp_audit.ram_valid       = true;
    tel->hp_audit.ram_pass        = true;
    tel->hp_audit.ram_duration_ms = 10U;
    tel->hp_audit.qa_and_irq_ok   = true;
    tel->hp_audit.all_audits_pass = true;

    tel->sensor.initialized       = true;
    tel->sensor.has_valid_sample  = true;
    tel->sensor.sample_updated    = true;
    tel->sensor.plausible         = true;
    tel->sensor.chip_id           = 0x61U;
    tel->sensor.i2c_addr          = 0x76U;
    tel->sensor.iaq_accuracy      = 0U;
    tel->sensor.cal_window_days   = 4U;
    tel->sensor.bsec_run_in_done  = false;
    tel->sensor.bsec_stab_done    = true;
    tel->sensor.warmup_elapsed_sec = 42U;
    tel->sensor.temperature_c     = 26.4f;
    tel->sensor.humidity_rh       = 51.2f;
    tel->sensor.pressure_hpa      = 925.5f;
    tel->sensor.gas_resistance_ohm = 84000.0f;
    tel->sensor.gas_baseline_ohm  = 84000.0f;
    tel->sensor.gas_percentage    = 12.0f;
    tel->sensor.eco2_ppm          = 500U;
    tel->sensor.iaq_index         = 50U;
    tel->sensor.static_iaq        = 50U;
    tel->sensor.tvoc_ppb          = 50U;
    tel->sensor.sample_count      = 42U;

    tel->relay.gpio_num           = 4;
    tel->relay.commanded_energized = true;
    tel->relay.actual_pin_level   = 1;
    tel->relay.readback_ok        = true;
    tel->relay.selftest_passed    = true;

    tel->iiot.state               = IIOT_STATE_PROVISIONING;
    tel->iiot.provisioned         = false;
    tel->iiot.qr_valid            = true;
    snprintf(tel->iiot.service_name, sizeof(tel->iiot.service_name), "PROV_C5A1B2");
    snprintf(tel->iiot.pop, sizeof(tel->iiot.pop), "94e2c510");
    snprintf(tel->iiot.node_id, sizeof(tel->iiot.node_id), "7C2C67C5A1B2");
    snprintf(tel->iiot.status_msg, sizeof(tel->iiot.status_msg), "SCAN QR IN RAINMAKER APP");
    snprintf(tel->iiot.qr_payload, sizeof(tel->iiot.qr_payload),
             "{\"ver\":\"v1\",\"name\":\"%s\",\"pop\":\"%s\",\"transport\":\"ble\"}",
             tel->iiot.service_name, tel->iiot.pop);
}

static void publish_initial_logs(void)
{
    char lines[EVENT_LOG_CAPACITY][40];
    event_log_severity_t sevs[EVENT_LOG_CAPACITY];

    for (size_t i = 0U; i < INITIAL_MOCK_LOG_COUNT; ++i) {
        snprintf(lines[i], sizeof(lines[i]), "%s", kInitialMockLogs[i].line);
        sevs[i] = kInitialMockLogs[i].sev;
    }
    ui_core_set_log_entries(&s_core, lines, sevs, INITIAL_MOCK_LOG_COUNT, false);
}

static void pc_periodic_tick(esp_gsp_handle_t ui, void *user_ctx)
{
    (void)ui;
    (void)user_ctx;

    if (ui_core_take_clear_log_request(&s_core)) {
        ui_core_set_log_entries(&s_core, NULL, NULL, 0U, true);
    }

    (void)ui_core_take_touch_activity(&s_core);

    s_tel.loop_count++;
    s_tel.lp_rx_count++;
    s_tel.ckpt_tx_count++;
    ui_core_apply_telemetry(&s_core, &s_tel);
}

esp_gsp_err_t gsp_bridge_app_init(esp_gsp_handle_t ui)
{
    esp_gsp_err_t err = ui_core_init(&s_core, ui, true, NULL, NULL);
    if (err != ESP_GSP_OK) {
        return err;
    }

    seed_mock_telemetry(&s_tel);
    ui_core_apply_telemetry(&s_core, &s_tel);
    publish_initial_logs();

    s_tick_timer = esp_gsp_timer_create(ui, 135U, pc_periodic_tick, NULL);
    if (s_tick_timer == NULL) {
        return ESP_GSP_ERR_NO_MEM;
    }
    return ESP_GSP_OK;
}

void gsp_bridge_app_deinit(esp_gsp_handle_t ui)
{
    if (s_tick_timer != NULL) {
        (void)esp_gsp_timer_delete(ui, s_tick_timer);
        s_tick_timer = NULL;
    }
}
