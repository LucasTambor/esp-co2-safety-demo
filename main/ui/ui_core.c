/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ui_core.h"

#include "bundle_gsp.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

/* Industrial dark-theme RGB888 color palette (identical to legacy LVGL HMI) */
#define UI_COL_BG_DARK       0x0D1117U
#define UI_COL_CARD_BG       0x161B22U
#define UI_COL_CARD_BORDER   0x30363DU
#define UI_COL_TEXT_PRIMARY  0xF0F6FCU
#define UI_COL_TEXT_MUTED    0x8B949EU
#define UI_COL_OK_GREEN      0x1F883DU
#define UI_COL_WARN_AMBER    0xD29922U
#define UI_COL_ALARM_RED     0xCF222EU
#define UI_COL_INIT_BLUE     0x1F6FEBU

static const char *const kDefaultQrPayload =
    "{\"ver\":\"v1\",\"name\":\"PROV_CO2\",\"pop\":\"abcd1234\",\"transport\":\"ble\"}";

static inline uint16_t rgb888_to_rgb565(uint32_t rgb)
{
    const uint32_t r = (rgb >> 16) & 0xFFU;
    const uint32_t g = (rgb >> 8) & 0xFFU;
    const uint32_t b = rgb & 0xFFU;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static const char *ui_lp_link_str(lp_link_state_t link_state)
{
    switch (link_state) {
    case LP_LINK_HANDSHAKE:     return "HANDSHAKE";
    case LP_LINK_ACTIVE:        return "ACTIVE";
    case LP_LINK_CKPT_WITHHELD: return "CKPT_WITHHELD";
    case LP_LINK_TIMEOUT:       return "TIMEOUT";
    default:                    return "UNKNOWN";
    }
}

static const char *ui_iiot_cloud_str(iiot_cloud_state_t cloud_state)
{
    switch (cloud_state) {
    case IIOT_STATE_INIT:            return "INIT";
    case IIOT_STATE_PROVISIONING:    return "BLE_PROV";
    case IIOT_STATE_CLAIMING:        return "CLAIMING";
    case IIOT_STATE_WIFI_CONNECTING: return "WIFI_WAIT";
    case IIOT_STATE_CLOUD_CONNECTED: return "CLOUD_OK";
    case IIOT_STATE_DISCONNECTED:    return "OFFLINE";
    default:                         return "UNKNOWN";
    }
}

static uint32_t severity_to_rgb888(event_log_severity_t sev)
{
    switch (sev) {
    case EVENT_LOG_SEV_ALARM:
        return UI_COL_ALARM_RED;
    case EVENT_LOG_SEV_WARN:
        return UI_COL_WARN_AMBER;
    case EVENT_LOG_SEV_MUTED:
    default:
        return UI_COL_TEXT_MUTED;
    }
}

static bool encode_qr_into_snapshot(ui_qr_snapshot_t *out, const char *payload)
{
    if (out == NULL || payload == NULL || payload[0] == '\0') {
        return false;
    }

    uint8_t scratch[UI_QR_BUF_BYTES];
    bool ok = qrcodegen_encodeText(payload,
                                   scratch,
                                   out->qrcode,
                                   qrcodegen_Ecc_MEDIUM,
                                   qrcodegen_VERSION_MIN,
                                   UI_QR_MAX_VERSION,
                                   qrcodegen_Mask_AUTO,
                                   true);
    if (!ok) {
        return false;
    }

    int sz = qrcodegen_getSize(out->qrcode);
    if (sz <= 0 || sz > UI_QR_CANVAS_SIZE) {
        out->qr_size = 0;
        return false;
    }

    int scale = UI_QR_CANVAS_SIZE / sz;
    if (scale < 1) {
        scale = 1;
    }
    out->qr_size = sz;
    out->scale   = scale;
    out->margin  = (UI_QR_CANVAS_SIZE - (sz * scale)) / 2;
    return true;
}

/* ==========================================================================
 * Non-Blocking ESP-GSP Framework Callbacks (Render-Task Context, Contract 1)
 * ========================================================================== */

static void draw_qr_canvas(const esp_gsp_canvas_surface_t *surface, void *user_ctx)
{
    const ui_core_t *core = (const ui_core_t *)user_ctx;
    if (surface == NULL || surface->pixels == NULL || core == NULL) {
        return;
    }

    const int idx = atomic_load_explicit(&core->active_qr_buf, memory_order_acquire) & 1;
    const ui_qr_snapshot_t *snap = &core->qr_bufs[idx];

    uint8_t *row_ptr = (uint8_t *)surface->pixels;
    for (uint16_t ry = 0U; ry < surface->height; ++ry) {
        const int y = (int)surface->y + (int)ry;

        if (surface->pixel_format == ESP_GSP_CANVAS_PIXEL_RGB565) {
            uint16_t *dst = (uint16_t *)row_ptr;
            for (uint16_t rx = 0U; rx < surface->width; ++rx) {
                const int x = (int)surface->x + (int)rx;
                bool dark = false;
                if (snap->qr_size > 0 && x >= snap->margin && y >= snap->margin) {
                    const int mx = (x - snap->margin) / snap->scale;
                    const int my = (y - snap->margin) / snap->scale;
                    if (mx >= 0 && mx < snap->qr_size && my >= 0 && my < snap->qr_size) {
                        dark = qrcodegen_getModule(snap->qrcode, mx, my);
                    }
                }
                dst[rx] = dark ? 0x0000U : 0xFFFFU;
            }
        } else {
            uint8_t *dst = row_ptr;
            for (uint16_t rx = 0U; rx < surface->width; ++rx) {
                const int x = (int)surface->x + (int)rx;
                bool dark = false;
                if (snap->qr_size > 0 && x >= snap->margin && y >= snap->margin) {
                    const int mx = (x - snap->margin) / snap->scale;
                    const int my = (y - snap->margin) / snap->scale;
                    if (mx >= 0 && mx < snap->qr_size && my >= 0 && my < snap->qr_size) {
                        dark = qrcodegen_getModule(snap->qrcode, mx, my);
                    }
                }
                const uint8_t v = dark ? 0x00U : 0xFFU;
                dst[rx * 3U + 0U] = v;
                dst[rx * 3U + 1U] = v;
                dst[rx * 3U + 2U] = v;
            }
        }
        row_ptr += surface->stride_bytes;
    }
}

static gsp_err_t bind_log_row(esp_gsp_handle_t ui,
                              esp_gsp_row_t row,
                              uint32_t item_index,
                              void *user_ctx)
{
    const ui_core_t *core = (const ui_core_t *)user_ctx;
    if (core == NULL) {
        return ESP_GSP_ERR_INVALID_ARG;
    }

    const int idx = atomic_load_explicit(&core->active_log_buf, memory_order_acquire) & 1;
    const ui_log_snapshot_t *snap = &core->log_bufs[idx];
    if (item_index >= snap->count || item_index >= EVENT_LOG_CAPACITY) {
        return gsp_main_log_row_row_set_lbl_text(ui, row, "");
    }

    (void)gsp_main_log_row_row_set_lbl_fg_color(ui, row, snap->fg_565[item_index]);
    return gsp_main_log_row_row_set_lbl_text(ui, row, snap->lines[item_index]);
}

static void on_ui_event(esp_gsp_handle_t ui, const esp_gsp_event_t *event, void *user_ctx)
{
    (void)ui;
    ui_core_t *core = (ui_core_t *)user_ctx;
    if (core == NULL || event == NULL) {
        return;
    }

    if (gsp_main_event_is_clear_log_click(event)) {
        atomic_store_explicit(&core->clear_log_pending, true, memory_order_release);
        atomic_store_explicit(&core->touch_activity_pending, true, memory_order_release);
        if (core->wake_cb != NULL) {
            core->wake_cb(core->wake_ctx);
        }
    }
}

static void on_pointer_sample(esp_gsp_handle_t ui,
                              int32_t x,
                              int32_t y,
                              bool pressed,
                              void *user_ctx)
{
    (void)ui;
    (void)x;
    (void)y;
    ui_core_t *core = (ui_core_t *)user_ctx;
    if (core == NULL) {
        return;
    }
    if (pressed) {
        atomic_store_explicit(&core->touch_activity_pending, true, memory_order_release);
    }
}

/* ==========================================================================
 * Application-Task Diff-Cached Update Helpers (Contract 2)
 * ========================================================================== */

typedef esp_err_t (*ui_text_setter_fn_t)(esp_gsp_handle_t gsp, const char *text);
typedef esp_err_t (*ui_color_setter_fn_t)(esp_gsp_handle_t gsp, uint32_t rgb888);

static void set_text_cached(esp_gsp_handle_t ui,
                            char *cache,
                            size_t cache_sz,
                            bool force,
                            const char *new_txt,
                            ui_text_setter_fn_t setter)
{
    if (ui == NULL || cache == NULL || cache_sz == 0U || new_txt == NULL || setter == NULL) {
        return;
    }
    if (!force && strcmp(cache, new_txt) == 0) {
        return;
    }
    size_t len = strlen(new_txt);
    if (len >= cache_sz) {
        len = cache_sz - 1U;
    }
    memcpy(cache, new_txt, len);
    cache[len] = '\0';
    (void)setter(ui, cache);
}

static void set_color_cached(esp_gsp_handle_t ui,
                             uint32_t *cached_col,
                             bool force,
                             uint32_t new_col,
                             ui_color_setter_fn_t setter)
{
    if (ui == NULL || cached_col == NULL || setter == NULL) {
        return;
    }
    if (!force && *cached_col == new_col) {
        return;
    }
    *cached_col = new_col;
    (void)setter(ui, new_col);
}

static void set_badge_status(esp_gsp_handle_t ui,
                             uint32_t *cached_col,
                             bool force,
                             bool valid,
                             bool pass,
                             ui_color_setter_fn_t setter)
{
    uint32_t col = UI_COL_INIT_BLUE;
    if (valid) {
        col = pass ? UI_COL_OK_GREEN : UI_COL_ALARM_RED;
    }
    set_color_cached(ui, cached_col, force, col, setter);
}

/* ==========================================================================
 * Public API
 * ========================================================================== */

#ifdef ESP_PLATFORM
esp_gsp_config_t ui_core_bundle_config(void)
{
    esp_gsp_config_t cfg = gsp_bundle_config();
    cfg.disable_swipe = true;
    return cfg;
}
#endif

esp_gsp_err_t ui_core_init(ui_core_t *core,
                           esp_gsp_handle_t ui,
                           bool hp_ram_audit_enabled,
                           ui_wake_worker_cb_t wake_cb,
                           void *wake_ctx)
{
    if (core == NULL || ui == NULL) {
        return ESP_GSP_ERR_INVALID_ARG;
    }

    memset(core, 0, sizeof(*core));
    core->ui                   = ui;
    core->log_list             = ESP_GSP_LIST_NONE;
    core->wake_cb              = wake_cb;
    core->wake_ctx             = wake_ctx;
    core->hp_ram_audit_enabled = hp_ram_audit_enabled;
    core->log_empty_visible    = true;
    core->sleep_blackout_visible = false;

    atomic_init(&core->clear_log_pending, false);
    atomic_init(&core->touch_activity_pending, false);
    atomic_init(&core->active_qr_buf, 0);
    atomic_init(&core->active_log_buf, 0);

    (void)encode_qr_into_snapshot(&core->qr_bufs[0], kDefaultQrPayload);
    snprintf(core->last_qr_payload, sizeof(core->last_qr_payload), "%s", kDefaultQrPayload);

    esp_gsp_err_t err = esp_gsp_on_event(ui, on_ui_event, core);
    if (err != ESP_GSP_OK) {
        return err;
    }
    err = esp_gsp_set_pointer_observer(ui, on_pointer_sample, core);
    if (err != ESP_GSP_OK) {
        return err;
    }

    core->log_list = gsp_main_log_list_bind(ui, bind_log_row, core);
    if (core->log_list == ESP_GSP_LIST_NONE) {
        return ESP_GSP_ERR_NO_MEM;
    }

    err = gsp_main_qr_image_canvas_set_draw_cb(ui, draw_qr_canvas, core);
    if (err != ESP_GSP_OK) {
        return err;
    }

    return ESP_GSP_OK;
}

void ui_core_set_handle(ui_core_t *core, esp_gsp_handle_t ui)
{
    if (core != NULL) {
        core->ui = ui;
    }
}

bool ui_core_take_clear_log_request(ui_core_t *core)
{
    if (core == NULL) {
        return false;
    }
    return atomic_exchange_explicit(&core->clear_log_pending, false, memory_order_acq_rel);
}

bool ui_core_take_touch_activity(ui_core_t *core)
{
    if (core == NULL) {
        return false;
    }
    return atomic_exchange_explicit(&core->touch_activity_pending, false, memory_order_acq_rel);
}

void ui_core_set_sleep_blackout(ui_core_t *core, bool visible)
{
    if (core == NULL || core->ui == NULL) {
        return;
    }
    if (core->sleep_blackout_visible != visible) {
        core->sleep_blackout_visible = visible;
        (void)gsp_main_sleep_blackout_set_visible(core->ui, visible);
    }
}

void ui_core_apply_telemetry(ui_core_t *core, const app_telemetry_t *tel)
{
    if (core == NULL || core->ui == NULL || tel == NULL) {
        return;
    }

    const esp_gsp_handle_t ui = core->ui;
    const bool force = !core->cache_seeded;
    char buf[96];

    /* ======================================================================
     * SCREEN 1 (Page 1) & SCREEN 3 (Page 0) Shared App State Banner
     * ====================================================================== */
    uint32_t banner_col = UI_COL_OK_GREEN;
    const char *banner_txt = "NORMAL - SAFE";
    switch (tel->state) {
    case APP_STATE_NORMAL:
        banner_col = UI_COL_OK_GREEN;
        banner_txt = "NORMAL - SAFE";
        break;
    case APP_STATE_WARNING:
        banner_col = UI_COL_WARN_AMBER;
        banner_txt = "CO2 WARNING";
        break;
    case APP_STATE_CO2_ALARM:
        banner_col = UI_COL_ALARM_RED;
        banner_txt = tel->alarm_manual_latch_waiting ? "ALARM (PRESS BTN)" : "CO2 ALARM - TRIP";
        break;
    case APP_STATE_PERIPH_FAULT:
        banner_col = UI_COL_ALARM_RED;
        banner_txt = tel->fault_injection_active ? "FAULT: HANG INJ" : "PERIPHERAL FAULT";
        break;
    case APP_STATE_INIT:
    default:
        banner_col = UI_COL_INIT_BLUE;
        banner_txt = "BOOT BIST INIT";
        break;
    }

    set_color_cached(ui, &core->app_banner_col, force, banner_col,
                     gsp_main_theme_set_app_banner_bg_rgb888);
    set_text_cached(ui, core->banner_state_txt, sizeof(core->banner_state_txt), force,
                    banner_txt, gsp_main_lbl_banner_state_set_text);

    /* Process & eCO2 Telemetry Card */
    set_text_cached(ui, core->hb_cloud_txt, sizeof(core->hb_cloud_txt), force,
                    ui_iiot_cloud_str(tel->iiot.state), gsp_main_lbl_hb_cloud_set_text);

    snprintf(buf, sizeof(buf), "LP:%04" PRIu32, tel->lp_rx_count % 10000U);
    set_text_cached(ui, core->hb_lp_txt, sizeof(core->hb_lp_txt), force,
                    buf, gsp_main_lbl_hb_lp_set_text);

    snprintf(buf, sizeof(buf), "%" PRIu16 " ppm", tel->sensor.eco2_ppm);
    set_text_cached(ui, core->eco2_val_txt, sizeof(core->eco2_val_txt), force,
                    buf, gsp_main_lbl_eco2_val_set_text);

    /* Bosch BSEC3 Calibration Period / Run-In & Accuracy Status Bar */
    const uint8_t win_days = (tel->sensor.cal_window_days != 0U) ? tel->sensor.cal_window_days : 4U;
    uint32_t cal_col = UI_COL_INIT_BLUE;
    const char *cal_badge_str = "WARMUP";

    if (tel->sensor.initialized && !tel->sensor.plausible) {
        cal_col = UI_COL_ALARM_RED;
        cal_badge_str = "SENS ERR";
        snprintf(buf, sizeof(buf), "Fault 0x%02" PRIx32, tel->sensor.fault_mask);
    } else if (!tel->sensor.has_valid_sample ||
               (!tel->sensor.bsec_run_in_done && tel->sensor.iaq_accuracy == 0U)) {
        const uint32_t mm = (tel->sensor.warmup_elapsed_sec / 60U) % 100U;
        const uint32_t ss = tel->sensor.warmup_elapsed_sec % 60U;
        cal_col = UI_COL_INIT_BLUE;
        cal_badge_str = "WARMUP";
        snprintf(buf, sizeof(buf), "Run-in %02" PRIu32 ":%02" PRIu32 "/~5m (%ud)",
                 mm, ss, (unsigned)win_days);
    } else {
        switch (tel->sensor.iaq_accuracy) {
        case 0U:
            cal_col = UI_COL_INIT_BLUE;
            cal_badge_str = "CAL 0/3";
            snprintf(buf, sizeof(buf), "Stabilizing (%ud Win)", (unsigned)win_days);
            break;
        case 1U:
            cal_col = UI_COL_WARN_AMBER;
            cal_badge_str = "CAL 1/3";
            snprintf(buf, sizeof(buf), "Learning (%ud Window)", (unsigned)win_days);
            break;
        case 2U:
            cal_col = UI_COL_WARN_AMBER;
            cal_badge_str = "CAL 2/3";
            snprintf(buf, sizeof(buf), "Trimming (%ud Window)", (unsigned)win_days);
            break;
        case 3U:
        default:
            cal_col = UI_COL_OK_GREEN;
            cal_badge_str = "CAL 3/3";
            snprintf(buf, sizeof(buf), "Calibrated (%ud Win)", (unsigned)win_days);
            break;
        }
    }

    set_color_cached(ui, &core->cal_badge_col, force, cal_col,
                     gsp_main_cal_badge_set_color_rgb888);
    set_text_cached(ui, core->cal_badge_txt, sizeof(core->cal_badge_txt), force,
                    cal_badge_str, gsp_main_lbl_cal_badge_set_text);
    set_text_cached(ui, core->cal_info_txt, sizeof(core->cal_info_txt), force,
                    buf, gsp_main_lbl_cal_info_set_text);

    snprintf(buf, sizeof(buf), "W:%" PRIu16 "  A:%" PRIu16 "  Rec<=%" PRIu16 " ppm",
             tel->warning_threshold_ppm,
             tel->alarm_threshold_ppm,
             tel->recovery_threshold_ppm);
    set_text_cached(ui, core->eco2_setpoints_txt, sizeof(core->eco2_setpoints_txt), force,
                    buf, gsp_main_lbl_eco2_setpoints_set_text);

    snprintf(buf, sizeof(buf), "T:%.1fC RH:%.0f%% G:%.0fk IAQ:%" PRIu16,
             (double)tel->sensor.temperature_c,
             (double)tel->sensor.humidity_rh,
             (double)(tel->sensor.gas_resistance_ohm / 1000.0f),
             tel->sensor.iaq_index);
    set_text_cached(ui, core->env_vals_txt, sizeof(core->env_vals_txt), force,
                    buf, gsp_main_lbl_env_vals_set_text);

    /* Fail-Safe Relay & Digital I/O Readback Card */
    const bool relay_closed = tel->relay.commanded_energized && (tel->relay.actual_pin_level == 1);
    const bool buzzer_active = (tel->state == APP_STATE_CO2_ALARM || tel->state == APP_STATE_PERIPH_FAULT);

    set_color_cached(ui, &core->relay_badge_col, force,
                     relay_closed ? UI_COL_OK_GREEN : UI_COL_ALARM_RED,
                     gsp_main_relay_badge_set_color_rgb888);

    snprintf(buf, sizeof(buf), "RELAY: %s (%d)",
             tel->relay.commanded_energized ? "CLOSED" : "OPEN",
             tel->relay.actual_pin_level);
    set_text_cached(ui, core->relay_state_txt, sizeof(core->relay_state_txt), force,
                    buf, gsp_main_lbl_relay_state_set_text);

    snprintf(buf, sizeof(buf), "IO4:%s BUZ:%s",
             tel->relay.readback_ok ? "OK" : "ERR",
             buzzer_active ? "ON" : "OFF");
    set_text_cached(ui, core->rdbk_io_txt, sizeof(core->rdbk_io_txt), force,
                    buf, gsp_main_lbl_rdbk_io_set_text);

    snprintf(buf, sizeof(buf), "SENS:%s ACC:%u",
             tel->sensor.plausible ? "OK" : "ERR",
             (unsigned)(tel->sensor.iaq_accuracy <= 3U ? tel->sensor.iaq_accuracy : 3U));
    set_text_cached(ui, core->rdbk_sens_txt, sizeof(core->rdbk_sens_txt), force,
                    buf, gsp_main_lbl_rdbk_sens_set_text);

    /* LP <-> HP Mailbox Communication Bar */
    snprintf(buf, sizeof(buf), "MBX:%s | QA/IRQ:%s",
             ui_lp_link_str(tel->lp_link_state),
             tel->hp_audit.qa_and_irq_ok ? "OK" : "WAIT");
    set_text_cached(ui, core->mbx_line1_txt, sizeof(core->mbx_line1_txt), force,
                    buf, gsp_main_lbl_mbx_line1_set_text);

    snprintf(buf, sizeof(buf), "RX:%" PRIu32 " CKPT:%" PRIu32 " M:%08" PRIx32 "h",
             tel->lp_rx_count, tel->ckpt_tx_count, tel->lp_bist.runtime_raw_mask);
    set_text_cached(ui, core->mbx_line2_txt, sizeof(core->mbx_line2_txt), force,
                    buf, gsp_main_lbl_mbx_line2_set_text);

    /* Granular LP-Core BIST & HP Host Audit Matrix */
    const bool lp_valid = (tel->lp_rx_count > 0U);
    set_badge_status(ui, &core->lp_badge_cols[0], force, lp_valid, tel->lp_bist.rt_cpu_reg,
                     gsp_main_lp_badge_0_set_color_rgb888);
    set_badge_status(ui, &core->lp_badge_cols[1], force, lp_valid, tel->lp_bist.rt_cpu_csr,
                     gsp_main_lp_badge_1_set_color_rgb888);
    set_badge_status(ui, &core->lp_badge_cols[2], force, lp_valid, tel->lp_bist.rt_ram_march_a,
                     gsp_main_lp_badge_2_set_color_rgb888);
    set_badge_status(ui, &core->lp_badge_cols[3], force, lp_valid, tel->lp_bist.rt_stack_canary,
                     gsp_main_lp_badge_3_set_color_rgb888);
    set_badge_status(ui, &core->lp_badge_cols[4], force, tel->lp_bist.postboot_received, tel->lp_bist.pb_flash_crc,
                     gsp_main_lp_badge_4_set_color_rgb888);

    set_badge_status(ui, &core->hp_badge_cols[0], force, tel->hp_audit.cpu_valid, tel->hp_audit.cpu_pass,
                     gsp_main_hp_badge_0_set_color_rgb888);
    set_badge_status(ui, &core->hp_badge_cols[1], force, tel->hp_audit.csr_valid, tel->hp_audit.csr_pass,
                     gsp_main_hp_badge_1_set_color_rgb888);
    if (core->hp_ram_audit_enabled) {
        set_badge_status(ui, &core->hp_badge_cols[2], force, tel->hp_audit.ram_valid, tel->hp_audit.ram_pass,
                         gsp_main_hp_badge_2_set_color_rgb888);
    } else {
        set_badge_status(ui, &core->hp_badge_cols[2], force, lp_valid, tel->hp_audit.qa_and_irq_ok,
                         gsp_main_hp_badge_2_set_color_rgb888);
    }

    /* ======================================================================
     * SCREEN 2 (Page 2): ESP RainMaker QR Code & Provisioning Status
     * ====================================================================== */
    uint32_t qr_col = UI_COL_INIT_BLUE;
    switch (tel->iiot.state) {
    case IIOT_STATE_CLOUD_CONNECTED:
        qr_col = UI_COL_OK_GREEN;
        break;
    case IIOT_STATE_CLAIMING:
    case IIOT_STATE_WIFI_CONNECTING:
        qr_col = UI_COL_WARN_AMBER;
        break;
    case IIOT_STATE_DISCONNECTED:
        qr_col = UI_COL_ALARM_RED;
        break;
    case IIOT_STATE_PROVISIONING:
    case IIOT_STATE_INIT:
    default:
        qr_col = UI_COL_INIT_BLUE;
        break;
    }

    set_color_cached(ui, &core->qr_status_col, force, qr_col,
                     gsp_main_theme_set_qr_status_bg_rgb888);

    if (tel->iiot.status_msg[0] != '\0') {
        set_text_cached(ui, core->qr_status_txt, sizeof(core->qr_status_txt), force,
                        tel->iiot.status_msg, gsp_main_lbl_qr_status_set_text);
    }

    if (tel->iiot.qr_valid &&
        tel->iiot.qr_payload[0] != '\0' &&
        strcmp(core->last_qr_payload, tel->iiot.qr_payload) != 0) {
        const int next_qr = (atomic_load_explicit(&core->active_qr_buf, memory_order_relaxed) ^ 1) & 1;
        if (encode_qr_into_snapshot(&core->qr_bufs[next_qr], tel->iiot.qr_payload)) {
            snprintf(core->last_qr_payload, sizeof(core->last_qr_payload), "%s", tel->iiot.qr_payload);
            atomic_store_explicit(&core->active_qr_buf, next_qr, memory_order_release);
            (void)gsp_main_qr_image_canvas_invalidate(ui);
        }
    }

    if (tel->iiot.service_name[0] != '\0') {
        snprintf(buf, sizeof(buf), "BLE:%s | PoP:%s",
                 tel->iiot.service_name,
                 (tel->iiot.pop[0] != '\0') ? tel->iiot.pop : "none");
        set_text_cached(ui, core->qr_creds_txt, sizeof(core->qr_creds_txt), force,
                        buf, gsp_main_lbl_qr_creds_set_text);
    }

    if (tel->iiot.node_id[0] != '\0') {
        snprintf(buf, sizeof(buf), "Node:%s  < Swipe Right", tel->iiot.node_id);
        set_text_cached(ui, core->qr_node_txt, sizeof(core->qr_node_txt), force,
                        buf, gsp_main_lbl_qr_node_set_text);
    }

    core->cache_seeded = true;
}

void ui_core_set_log_entries(ui_core_t *core,
                             const char lines[][40],
                             const event_log_severity_t *severities,
                             size_t count,
                             bool scroll_to_top)
{
    if (core == NULL || core->ui == NULL) {
        return;
    }

    if (count > EVENT_LOG_CAPACITY) {
        count = EVENT_LOG_CAPACITY;
    }

    const int next_buf = (atomic_load_explicit(&core->active_log_buf, memory_order_relaxed) ^ 1) & 1;
    ui_log_snapshot_t *snap = &core->log_bufs[next_buf];
    snap->count = (uint32_t)count;

    for (size_t i = 0U; i < count; ++i) {
        snprintf(snap->lines[i], sizeof(snap->lines[i]), "%s",
                 (lines != NULL) ? lines[i] : "");
        const event_log_severity_t sev = (severities != NULL) ? severities[i] : EVENT_LOG_SEV_MUTED;
        snap->fg_565[i] = rgb888_to_rgb565(severity_to_rgb888(sev));
    }

    atomic_store_explicit(&core->active_log_buf, next_buf, memory_order_release);

    const bool show_empty = (count == 0U);
    if (core->log_empty_visible != show_empty) {
        core->log_empty_visible = show_empty;
        (void)gsp_main_lbl_log_empty_set_visible(core->ui, show_empty);
    }

    if (core->log_list != ESP_GSP_LIST_NONE) {
        (void)gsp_main_log_list_set_total(core->ui, core->log_list, (uint32_t)count);
        (void)gsp_main_log_list_refresh(core->ui, core->log_list);
        if (scroll_to_top) {
            (void)esp_gsp_list_scroll_to(core->ui, core->log_list, 0);
        }
    }
}

void ui_core_quiesce_for_stop(ui_core_t *core)
{
    if (core == NULL || core->ui == NULL) {
        return;
    }
    (void)gsp_main_qr_image_canvas_stop(core->ui);
    (void)esp_gsp_on_event(core->ui, NULL, NULL);
    (void)esp_gsp_set_pointer_observer(core->ui, NULL, NULL);
}
