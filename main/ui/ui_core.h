/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Hardware-agnostic ESP-GSP UI Core for the 240x284 Industrial CO2 Safety HMI.
 *
 * Shared identically between the ESP32-C5 firmware (main/ui_dashboard.c) and
 * the PC sim_bridge preview/test runner (pc/platform_pc.c).
 *
 * Enforces all ESP-GSP Runtime Contracts:
 *  - Contract 1: Render-task callbacks (events, pointer observer, list binder,
 *    QR Canvas direct-draw) never block, allocate, log, or touch NVS/mutexes.
 *  - Contract 2: Application worker owns telemetry formatting, QR encoding,
 *    and event-log snapshotting, driving GSP through diff-cached async setters.
 *  - Contract 3: ui_core_quiesce_for_stop() stops the QR Canvas and clears
 *    registered callbacks prior to an explicit esp_gsp_flush() + esp_gsp_stop().
 */

#pragma once

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_gsp.h"
#include "app_controller.h"
#include "event_log.h"
#include "qrcodegen.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_QR_CANVAS_SIZE  138
#define UI_QR_MAX_VERSION  10
#define UI_QR_BUF_BYTES    qrcodegen_BUFFER_LEN_FOR_VERSION(UI_QR_MAX_VERSION)

typedef void (*ui_wake_worker_cb_t)(void *ctx);

typedef struct {
    uint8_t qrcode[UI_QR_BUF_BYTES];
    int     qr_size;
    int     scale;
    int     margin;
} ui_qr_snapshot_t;

typedef struct {
    uint32_t count;
    char     lines[EVENT_LOG_CAPACITY][40];
    uint16_t fg_565[EVENT_LOG_CAPACITY];
} ui_log_snapshot_t;

typedef struct {
    esp_gsp_handle_t    ui;
    esp_gsp_list_t      log_list;
    ui_wake_worker_cb_t wake_cb;
    void               *wake_ctx;
    bool                hp_ram_audit_enabled;

    /* Lock-free flags written by render-task callbacks, consumed by app worker */
    atomic_bool         clear_log_pending;
    atomic_bool         touch_activity_pending;

    /* Double-buffered immutable snapshots read by render-task callbacks */
    atomic_int          active_qr_buf;
    ui_qr_snapshot_t    qr_bufs[2];

    atomic_int          active_log_buf;
    ui_log_snapshot_t   log_bufs[2];

    /* Diff caches to suppress redundant async GSP command submissions */
    bool                cache_seeded;
    uint32_t            app_banner_col;
    uint32_t            cal_badge_col;
    uint32_t            relay_badge_col;
    uint32_t            qr_status_col;
    uint32_t            lp_badge_cols[5];
    uint32_t            hp_badge_cols[3];
    bool                log_empty_visible;
    bool                sleep_blackout_visible;

    char                banner_state_txt[32];
    char                hb_cloud_txt[16];
    char                hb_lp_txt[16];
    char                eco2_val_txt[24];
    char                cal_badge_txt[16];
    char                cal_info_txt[48];
    char                eco2_setpoints_txt[96];
    char                env_vals_txt[96];
    char                relay_state_txt[32];
    char                rdbk_io_txt[32];
    char                rdbk_sens_txt[32];
    char                mbx_line1_txt[96];
    char                mbx_line2_txt[96];
    char                qr_status_txt[64];
    char                qr_creds_txt[96];
    char                qr_node_txt[96];
    char                last_qr_payload[160];
} ui_core_t;

#ifdef ESP_PLATFORM
/**
 * @brief Return the generated embedded GSP bundle configuration (ESP-IDF builds).
 */
esp_gsp_config_t ui_core_bundle_config(void);
#endif

/**
 * @brief Initialize UI core state and register non-blocking render-task
 *        callbacks, list binder, and QR Canvas direct-draw callback.
 *
 * Safe to invoke inside esp_gsp_esp_lcd_start_prepared()'s prepare callback or
 * gsp_bridge_app_init() on PC.
 */
esp_gsp_err_t ui_core_init(ui_core_t *core,
                           esp_gsp_handle_t ui,
                           bool hp_ram_audit_enabled,
                           ui_wake_worker_cb_t wake_cb,
                           void *wake_ctx);

/**
 * @brief Update the bound esp_gsp_handle_t after esp_gsp_esp_lcd_resume_paused().
 */
void ui_core_set_handle(ui_core_t *core, esp_gsp_handle_t ui);

/**
 * @brief Consume and clear any pending "CLEAR LOG" button click flag.
 */
bool ui_core_take_clear_log_request(ui_core_t *core);

/**
 * @brief Consume and clear any pending touch-activity notification flag.
 */
bool ui_core_take_touch_activity(ui_core_t *core);

/**
 * @brief Toggle the full-screen pure-black IPS sleep overlay layer.
 */
void ui_core_set_sleep_blackout(ui_core_t *core, bool visible);

/**
 * @brief Project the latest application telemetry snapshot onto Screen 1,
 *        Screen 2, and Screen 3 banners via asynchronous GSP setters.
 */
void ui_core_apply_telemetry(ui_core_t *core, const app_telemetry_t *tel);

/**
 * @brief Atomically publish a formatted newest-first event log snapshot into
 *        the double-buffered list store and refresh Screen 3's recycled list.
 */
void ui_core_set_log_entries(ui_core_t *core,
                             const char lines[][40],
                             const event_log_severity_t *severities,
                             size_t count,
                             bool scroll_to_top);

/**
 * @brief Stop the QR Canvas and unregister framework callbacks prior to
 *        shutdown synchronization (Contract 3).
 */
void ui_core_quiesce_for_stop(ui_core_t *core);

#ifdef __cplusplus
}
#endif
