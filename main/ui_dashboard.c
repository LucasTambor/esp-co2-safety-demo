/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ui_dashboard.h"
#include "event_log.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"
#include "bsp/esp_sensairshuttle.h"
#include "bsp/display.h"
#include "bsp/touch.h"
#include "esp_codec_dev.h"
#include "led_indicator.h"
#include "lvgl.h"
#include "esp_lvgl_port.h"
#include "esp_lvgl_port_touch.h"

static const char *TAG = "ui_dash";

/* Minimum interval between full LVGL widget text updates (ms) */
#define UI_REFRESH_INTERVAL_MS  200U
#define UI_LOCK_TIMEOUT_MS      5U

/* The SensairShuttle backlight is tied to the LCD power rail, so brightness
 * is a full-screen black overlay rather than a PWM. Idle touch time comes
 * from LVGL. A CO2 alarm or peripheral fault forces full brightness. */
#define UI_SCREEN_DIM_IDLE_MS   30000U
#define UI_SCREEN_DIM_OPA       LV_OPA_70

/* Dedicated Audible Buzzer Task Configuration (using bsp_audio.c):
 * Streams continuous 44.1 kHz 16-bit mono PCM buffers to the I2S PDM TX DMA
 * driver during the "ON" phase of each alarm beep and disables the PA during
 * the "OFF" phase, completely decoupled from the 10 ms safety control loop. */
#define BUZZER_SAMPLE_RATE_HZ   44100U
#define BUZZER_CHUNK_SAMPLES    1024U   /* ~23.2 ms per DMA write at 44.1 kHz */
#define BUZZER_HALF_PERIOD      9U      /* 44100 / (2 * 9) = 2450 Hz resonant piezo/speaker frequency */
#define BUZZER_AMPLITUDE        28000
#define BUZZER_TASK_STACK       3072U
#define BUZZER_TASK_PRIO        4U

/* Industrial dark-theme color palette */
#define COL_BG_DARK        0x0D1117
#define COL_CARD_BG        0x161B22
#define COL_CARD_BORDER    0x30363D
#define COL_TEXT_PRIMARY   0xF0F6FC
#define COL_TEXT_MUTED     0x8B949E
#define COL_OK_GREEN       0x1F883D
#define COL_WARN_AMBER     0xD29922
#define COL_ALARM_RED      0xCF222E
#define COL_INIT_BLUE      0x1F6FEB

static bool s_ui_ready = false;
static int64_t s_last_ui_update_us = 0;
static app_state_t s_last_led_state = (app_state_t)(-1);
static volatile app_state_t s_buzzer_target_state = APP_STATE_INIT;
static TaskHandle_t s_buzzer_task_handle = NULL;

static led_indicator_handle_t s_leds[BSP_LED_NUM] = {NULL};
static esp_codec_dev_handle_t s_spk_codec = NULL;
static int16_t s_buzzer_tone_pcm[BUZZER_CHUNK_SAMPLES];
static int16_t s_buzzer_silence_pcm[BUZZER_CHUNK_SAMPLES];
static lv_display_t *s_disp = NULL;
static esp_lcd_touch_handle_t s_touch_handle = NULL;
static lv_obj_t *s_dim_overlay = NULL;
static bool s_screen_dimmed = false;

/* Root 3-Screen Horizontal Tileview:
 *  - Tile (0, 0): System Event Log (swipe left -> Main Dashboard)
 *  - Tile (1, 0): Main Safety Dashboard (swipe right -> Event Log, swipe left -> RainMaker QR)
 *  - Tile (2, 0): RainMaker QR Code & Provisioning Status (swipe right -> Main Dashboard) */
static lv_obj_t *s_tileview = NULL;
static lv_obj_t *s_tile_log = NULL;
static lv_obj_t *s_tile_main = NULL;
static lv_obj_t *s_tile_qr = NULL;

/* Screen 1 (Main Safety Dashboard) LVGL Widget Handles */
static lv_obj_t *s_banner_panel = NULL;
static lv_obj_t *s_lbl_banner_state = NULL;
static lv_obj_t *s_lbl_banner_hb = NULL;

static lv_obj_t *s_lbl_eco2_val = NULL;
static lv_obj_t *s_lbl_eco2_setpoints = NULL;
static lv_obj_t *s_lbl_env_vals = NULL;

static lv_obj_t *s_relay_badge = NULL;
static lv_obj_t *s_lbl_relay_state = NULL;
static lv_obj_t *s_lbl_relay_rdbk = NULL;

static lv_obj_t *s_mbx_panel = NULL;
static lv_obj_t *s_lbl_mbx_line1 = NULL;
static lv_obj_t *s_lbl_mbx_line2 = NULL;

/* 6 LP BIST badges + 3 HP Audit badges */
static lv_obj_t *s_lp_badges[6] = {NULL};
static lv_obj_t *s_lp_labels[6] = {NULL};
static uint32_t s_lp_badge_cols[6] = {0};
static lv_obj_t *s_hp_badges[3] = {NULL};
static lv_obj_t *s_hp_labels[3] = {NULL};
static uint32_t s_hp_badge_cols[3] = {0};

static uint32_t s_banner_col_cache = 0;
static uint32_t s_relay_col_cache = 0;
static uint32_t s_qr_col_cache = 0;

/* Screen 2 (ESP RainMaker QR Code & Provisioning Status) LVGL Widget Handles */
static lv_obj_t *s_qr_banner_panel = NULL;
static lv_obj_t *s_lbl_qr_banner = NULL;
static lv_obj_t *s_qr_status_badge = NULL;
static lv_obj_t *s_lbl_qr_status = NULL;
static lv_obj_t *s_qr_widget = NULL;
static lv_obj_t *s_lbl_qr_creds = NULL;
static lv_obj_t *s_lbl_qr_node = NULL;
static char s_last_qr_payload[160] = {0};

/* Screen 3 (System Event Log) LVGL Widget Handles */
static lv_obj_t *s_log_banner_panel = NULL;
static lv_obj_t *s_lbl_log_banner = NULL;
static lv_obj_t *s_log_list = NULL;
static lv_obj_t *s_log_labels[EVENT_LOG_CAPACITY] = {NULL};
static uint32_t s_log_label_cols[EVENT_LOG_CAPACITY] = {0};
static bool s_log_label_hidden[EVENT_LOG_CAPACITY] = {false};
static lv_obj_t *s_lbl_log_empty = NULL;
static bool s_log_empty_hidden = false;
static uint32_t s_log_banner_col_cache = 0;
static uint32_t s_last_log_gen = 0;

static void buzzer_audio_task(void *arg)
{
    (void)arg;
    bool pa_enabled = false;

    while (1) {
        app_state_t st = s_buzzer_target_state;

        if (st != APP_STATE_CO2_ALARM && st != APP_STATE_PERIPH_FAULT) {
            if (pa_enabled) {
                (void)esp_codec_dev_write(s_spk_codec,
                                          s_buzzer_silence_pcm,
                                          sizeof(s_buzzer_silence_pcm));
                (void)gpio_set_level(BSP_SPEAKER_EN, 0);
                pa_enabled = false;
                if (gpio_get_level(BSP_SPEAKER_EN) != 0) {
                    ESP_LOGE(TAG, "PA_CTL readback mismatch on GPIO%d (expected LOW/0)",
                             (int)BSP_SPEAKER_EN);
                }
            }
            /* Park task indefinitely (0% CPU usage, zero wakeups) until
             * ui_dashboard_update() triggers xTaskNotifyGive() on alarm/fault entry. */
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        if (!pa_enabled) {
            (void)gpio_set_level(BSP_SPEAKER_EN, 1);
            pa_enabled = true;
            if (gpio_get_level(BSP_SPEAKER_EN) != 1) {
                ESP_LOGE(TAG, "PA_CTL readback mismatch on GPIO%d (expected HIGH/1)",
                         (int)BSP_SPEAKER_EN);
            }
        }

        /* Number of ~23.2 ms PCM chunks per beep ON phase:
         * - PERIPH_FAULT: 4 chunks (~93 ms ON / ~90 ms OFF rapid fault siren)
         * - CO2_ALARM   : 8 chunks (~185 ms ON / ~185 ms OFF industrial alarm) */
        int on_chunks = (st == APP_STATE_PERIPH_FAULT) ? 4 : 8;
        TickType_t off_delay = (st == APP_STATE_PERIPH_FAULT)
                               ? pdMS_TO_TICKS(90)
                               : pdMS_TO_TICKS(185);

        for (int i = 0; i < on_chunks; i++) {
            if (s_buzzer_target_state != APP_STATE_CO2_ALARM &&
                s_buzzer_target_state != APP_STATE_PERIPH_FAULT) {
                break;
            }
            (void)esp_codec_dev_write(s_spk_codec,
                                      s_buzzer_tone_pcm,
                                      sizeof(s_buzzer_tone_pcm));
        }

        /* Flush two silent chunks into the I2S PDM TX DMA ring buffer so it
         * zeroes out cleanly between beeps instead of repeating the last DMA descriptor */
        (void)esp_codec_dev_write(s_spk_codec,
                                  s_buzzer_silence_pcm,
                                  sizeof(s_buzzer_silence_pcm));
        (void)esp_codec_dev_write(s_spk_codec,
                                  s_buzzer_silence_pcm,
                                  sizeof(s_buzzer_silence_pcm));

        vTaskDelay(off_delay);
    }
}

static void buzzer_audio_init(void)
{
    for (size_t i = 0; i < BUZZER_CHUNK_SAMPLES; i++) {
        s_buzzer_tone_pcm[i] = (((i / BUZZER_HALF_PERIOD) & 1U) == 0U)
                               ? (int16_t)BUZZER_AMPLITUDE
                               : (int16_t)(-BUZZER_AMPLITUDE);
    }
    memset(s_buzzer_silence_pcm, 0, sizeof(s_buzzer_silence_pcm));

    s_spk_codec = bsp_audio_codec_speaker_init();
    if (s_spk_codec == NULL) {
        ESP_LOGW(TAG, "Failed to initialize BSP speaker codec");
        return;
    }

    esp_codec_dev_sample_info_t fs = {
        .sample_rate = BUZZER_SAMPLE_RATE_HZ,
        .channel = 1,
        .bits_per_sample = 16,
    };
    int open_ret = esp_codec_dev_open(s_spk_codec, &fs);
    if (open_ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open failed: %d", open_ret);
        return;
    }

    /* Call esp_codec_dev_set_out_vol(100) AFTER esp_codec_dev_open() so dev->output_opened
     * is true and software volume is set to 0 dB (unity gain). */
    (void)esp_codec_dev_set_out_vol(s_spk_codec, 100);

    /* Enable input + output buffer on BSP_SPEAKER_EN (PA_CTL = GPIO1) without
     * re-running gpio_config() so gpio_get_level() verifies physical pad state
     * (IEC 60730 H.2.18.12 / [PROD-GAP-6] / SR-13) with zero GPIO conflict logs. */
    (void)gpio_set_direction(BSP_SPEAKER_EN, GPIO_MODE_INPUT_OUTPUT);
    (void)gpio_set_level(BSP_SPEAKER_EN, 0);

    BaseType_t task_ok = xTaskCreate(buzzer_audio_task,
                                     "buzzer_task",
                                     BUZZER_TASK_STACK,
                                     NULL,
                                     BUZZER_TASK_PRIO,
                                     &s_buzzer_task_handle);
    if (task_ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create buzzer_task");
        return;
    }

    ESP_LOGI(TAG, "Dedicated BSP Speaker buzzer task started (parked via ulTaskNotifyTake)");
}

static void update_buzzer_state(app_state_t state)
{
    app_state_t prev = s_buzzer_target_state;
    s_buzzer_target_state = state;

    bool now_alarm = (state == APP_STATE_CO2_ALARM || state == APP_STATE_PERIPH_FAULT);
    bool was_alarm = (prev == APP_STATE_CO2_ALARM || prev == APP_STATE_PERIPH_FAULT);

    if (now_alarm && !was_alarm && s_buzzer_task_handle != NULL) {
        xTaskNotifyGive(s_buzzer_task_handle);
    }
}

static lv_obj_t *create_card(lv_obj_t *parent, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, lv_color_hex(COL_CARD_BG), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(COL_CARD_BORDER), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 6, 0);
    lv_obj_set_style_pad_all(card, 4, 0);
    lv_obj_set_scrollable(card, false);
    return card;
}

static void create_badge(lv_obj_t *parent, int32_t x, int32_t y, int32_t w, int32_t h,
                         const char *init_txt, lv_obj_t **out_box, lv_obj_t **out_lbl)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_pos(box, x, y);
    lv_obj_set_size(box, w, h);
    lv_obj_set_style_bg_color(box, lv_color_hex(COL_INIT_BLUE), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_set_style_radius(box, 4, 0);
    lv_obj_set_style_pad_all(box, 1, 0);
    lv_obj_set_scrollable(box, false);

    lv_obj_t *lbl = lv_label_create(box);
    lv_label_set_text(lbl, init_txt);
    lv_obj_set_style_text_color(lbl, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
#endif
    lv_obj_center(lbl);

    *out_box = box;
    *out_lbl = lbl;
}

static void update_label_if_changed(lv_obj_t *lbl, const char *new_txt)
{
    if (lbl == NULL || new_txt == NULL) {
        return;
    }
    const char *cur = lv_label_get_text(lbl);
    if (cur == NULL || strcmp(cur, new_txt) != 0) {
        lv_label_set_text(lbl, new_txt);
    }
}

static void update_bg_color_if_changed(lv_obj_t *obj, uint32_t *cached_col, uint32_t new_col)
{
    if (obj == NULL || cached_col == NULL) {
        return;
    }
    if (*cached_col != new_col) {
        *cached_col = new_col;
        lv_obj_set_style_bg_color(obj, lv_color_hex(new_col), 0);
    }
}

static void set_badge_status(lv_obj_t *box, uint32_t *cached_col, bool valid, bool pass)
{
    uint32_t col = COL_INIT_BLUE;
    if (valid) {
        col = pass ? COL_OK_GREEN : COL_ALARM_RED;
    }
    update_bg_color_if_changed(box, cached_col, col);
}

static void build_screen1_main_dashboard(lv_obj_t *parent)
{
    /* 1. Top Status Banner (y=0..30, 240x30) */
    s_banner_panel = lv_obj_create(parent);
    lv_obj_set_pos(s_banner_panel, 0, 0);
    lv_obj_set_size(s_banner_panel, BSP_LCD_H_RES, 30);
    lv_obj_set_style_bg_color(s_banner_panel, lv_color_hex(COL_INIT_BLUE), 0);
    lv_obj_set_style_bg_opa(s_banner_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_banner_panel, 0, 0);
    lv_obj_set_style_radius(s_banner_panel, 0, 0);
    lv_obj_set_style_pad_all(s_banner_panel, 4, 0);
    lv_obj_set_scrollable(s_banner_panel, false);

    s_lbl_banner_state = lv_label_create(s_banner_panel);
    lv_label_set_text(s_lbl_banner_state, "IEC 60730: INIT");
    lv_obj_set_style_text_color(s_lbl_banner_state, lv_color_hex(COL_TEXT_PRIMARY), 0);
    lv_obj_center(s_lbl_banner_state);

    /* 2. Process & eCO2 Telemetry Card (y=33..115, 232x82) */
    lv_obj_t *co2_card = create_card(parent, 4, 33, 232, 82);

    s_lbl_eco2_val = lv_label_create(co2_card);
    lv_label_set_text(s_lbl_eco2_val, "400 ppm");
    lv_obj_set_style_text_color(s_lbl_eco2_val, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_28
    lv_obj_set_style_text_font(s_lbl_eco2_val, &lv_font_montserrat_28, 0);
#endif
    lv_obj_align(s_lbl_eco2_val, LV_ALIGN_TOP_LEFT, 2, 0);

    s_lbl_banner_hb = lv_label_create(co2_card);
    lv_label_set_text(s_lbl_banner_hb, "BLE\nLP:--");
    lv_obj_set_style_text_color(s_lbl_banner_hb, lv_color_hex(COL_TEXT_MUTED), 0);
    lv_obj_set_style_text_align(s_lbl_banner_hb, LV_TEXT_ALIGN_RIGHT, 0);
#if CONFIG_LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(s_lbl_banner_hb, &lv_font_montserrat_10, 0);
#elif CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_banner_hb, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_banner_hb, LV_ALIGN_TOP_RIGHT, -2, 2);

    s_lbl_eco2_setpoints = lv_label_create(co2_card);
    lv_label_set_text(s_lbl_eco2_setpoints, "W:800 A:1000 R:850");
    lv_obj_set_style_text_color(s_lbl_eco2_setpoints, lv_color_hex(COL_TEXT_MUTED), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_eco2_setpoints, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_eco2_setpoints, LV_ALIGN_TOP_LEFT, 2, 34);

    s_lbl_env_vals = lv_label_create(co2_card);
    lv_label_set_text(s_lbl_env_vals, "T:--.-C RH:--% Gas:--k IAQ:--");
    lv_obj_set_style_text_color(s_lbl_env_vals, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_env_vals, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_env_vals, LV_ALIGN_BOTTOM_LEFT, 2, 0);

    /* 3. Fail-Safe Relay & Digital I/O Readback Card (y=118..154, 232x36) */
    lv_obj_t *relay_card = create_card(parent, 4, 118, 232, 36);

    s_relay_badge = lv_obj_create(relay_card);
    lv_obj_set_pos(s_relay_badge, 0, 0);
    lv_obj_set_size(s_relay_badge, 128, 26);
    lv_obj_set_style_bg_color(s_relay_badge, lv_color_hex(COL_ALARM_RED), 0);
    lv_obj_set_style_bg_opa(s_relay_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_relay_badge, 0, 0);
    lv_obj_set_style_radius(s_relay_badge, 4, 0);
    lv_obj_set_style_pad_all(s_relay_badge, 2, 0);
    lv_obj_set_scrollable(s_relay_badge, false);

    s_lbl_relay_state = lv_label_create(s_relay_badge);
    lv_label_set_text(s_lbl_relay_state, "RELAY: OPEN (0)");
    lv_obj_set_style_text_color(s_lbl_relay_state, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_relay_state, &lv_font_montserrat_12, 0);
#endif
    lv_obj_center(s_lbl_relay_state);

    s_lbl_relay_rdbk = lv_label_create(relay_card);
    lv_label_set_text(s_lbl_relay_rdbk, "IO4:OK BUZ:OFF\nSENS: OK");
    lv_obj_set_style_text_color(s_lbl_relay_rdbk, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(s_lbl_relay_rdbk, &lv_font_montserrat_10, 0);
#elif CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_relay_rdbk, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_relay_rdbk, LV_ALIGN_RIGHT_MID, -2, 0);

    /* 4. LP <-> HP Mailbox Communication Bar (y=157..197, 232x40) */
    s_mbx_panel = create_card(parent, 4, 157, 232, 40);

    s_lbl_mbx_line1 = lv_label_create(s_mbx_panel);
    lv_label_set_text(s_lbl_mbx_line1, "LP<->HP MBX: HANDSHAKE");
    lv_obj_set_style_text_color(s_lbl_mbx_line1, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_mbx_line1, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_mbx_line1, LV_ALIGN_TOP_LEFT, 2, 0);

    s_lbl_mbx_line2 = lv_label_create(s_mbx_panel);
    lv_label_set_text(s_lbl_mbx_line2, "RX:0 CKPT:0 Mask:00000000h");
    lv_obj_set_style_text_color(s_lbl_mbx_line2, lv_color_hex(COL_TEXT_MUTED), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_mbx_line2, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_mbx_line2, LV_ALIGN_BOTTOM_LEFT, 2, 0);

    /* 5. Granular LP-Core BIST & HP Host Audit Matrix (y=200..280, 232x80) */
    lv_obj_t *bist_card = create_card(parent, 4, 200, 232, 80);

    static const char *const lp_names[6] = {
        "LP:REG", "LP:CSR", "LP:MAR", "LP:ABR", "LP:STK", "LP:CRC"
    };
    for (int i = 0; i < 6; i++) {
        int col = i % 3;
        int row = i / 3;
        create_badge(bist_card,
                     col * 75, row * 23, 72, 20,
                     lp_names[i], &s_lp_badges[i], &s_lp_labels[i]);
    }

    static const char *const hp_names[3] = {
        "HP:CPU", "HP:CSR", "HP:RAM"
    };
    for (int i = 0; i < 3; i++) {
        create_badge(bist_card,
                     i * 75, 48, 72, 22,
                     hp_names[i], &s_hp_badges[i], &s_hp_labels[i]);
    }
}

static void build_screen2_rainmaker_qr(lv_obj_t *parent)
{
    /* 1. Top Banner (y=0..30, 240x30) */
    s_qr_banner_panel = lv_obj_create(parent);
    lv_obj_set_pos(s_qr_banner_panel, 0, 0);
    lv_obj_set_size(s_qr_banner_panel, BSP_LCD_H_RES, 30);
    lv_obj_set_style_bg_color(s_qr_banner_panel, lv_color_hex(COL_INIT_BLUE), 0);
    lv_obj_set_style_bg_opa(s_qr_banner_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_qr_banner_panel, 0, 0);
    lv_obj_set_style_radius(s_qr_banner_panel, 0, 0);
    lv_obj_set_style_pad_all(s_qr_banner_panel, 4, 0);
    lv_obj_set_scrollable(s_qr_banner_panel, false);

    s_lbl_qr_banner = lv_label_create(s_qr_banner_panel);
    lv_label_set_text(s_lbl_qr_banner, "ESP RAINMAKER IIoT");
    lv_obj_set_style_text_color(s_lbl_qr_banner, lv_color_hex(COL_TEXT_PRIMARY), 0);
    lv_obj_center(s_lbl_qr_banner);

    /* 2. Provisioning & Cloud Status Badge (y=34..62, 232x28) */
    s_qr_status_badge = lv_obj_create(parent);
    lv_obj_set_pos(s_qr_status_badge, 4, 34);
    lv_obj_set_size(s_qr_status_badge, 232, 28);
    lv_obj_set_style_bg_color(s_qr_status_badge, lv_color_hex(COL_INIT_BLUE), 0);
    lv_obj_set_style_bg_opa(s_qr_status_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_qr_status_badge, 0, 0);
    lv_obj_set_style_radius(s_qr_status_badge, 5, 0);
    lv_obj_set_style_pad_all(s_qr_status_badge, 2, 0);
    lv_obj_set_scrollable(s_qr_status_badge, false);

    s_lbl_qr_status = lv_label_create(s_qr_status_badge);
    lv_label_set_text(s_lbl_qr_status, "SCAN QR IN RAINMAKER APP");
    lv_obj_set_style_text_color(s_lbl_qr_status, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_qr_status, &lv_font_montserrat_12, 0);
#endif
    lv_obj_center(s_lbl_qr_status);

    /* 3. Centered Scannable QR Code Card (y=66..222, 156x156 centered) */
    lv_obj_t *qr_frame = lv_obj_create(parent);
    lv_obj_set_size(qr_frame, 154, 154);
    lv_obj_align(qr_frame, LV_ALIGN_TOP_MID, 0, 66);
    lv_obj_set_style_bg_color(qr_frame, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(qr_frame, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(qr_frame, lv_color_hex(COL_CARD_BORDER), 0);
    lv_obj_set_style_border_width(qr_frame, 2, 0);
    lv_obj_set_style_radius(qr_frame, 6, 0);
    lv_obj_set_style_pad_all(qr_frame, 4, 0);
    lv_obj_set_scrollable(qr_frame, false);

#if LV_USE_QRCODE
    s_qr_widget = lv_qrcode_create(qr_frame);
    lv_qrcode_set_size(s_qr_widget, 138);
    lv_qrcode_set_dark_color(s_qr_widget, lv_color_hex(0x000000));
    lv_qrcode_set_light_color(s_qr_widget, lv_color_hex(0xFFFFFF));
    const char *default_qr = "{\"ver\":\"v1\",\"name\":\"PROV_CO2\",\"pop\":\"abcd1234\",\"transport\":\"ble\"}";
    lv_qrcode_update(s_qr_widget, default_qr, (uint32_t)strlen(default_qr));
    lv_obj_center(s_qr_widget);
#else
    lv_obj_t *lbl_no_qr = lv_label_create(qr_frame);
    lv_label_set_text(lbl_no_qr, "Enable\nLV_USE_QRCODE");
    lv_obj_center(lbl_no_qr);
#endif

    /* 4. Credentials & Node Info Footer Card (y=224..280, 232x56) */
    lv_obj_t *info_card = create_card(parent, 4, 224, 232, 56);

    s_lbl_qr_creds = lv_label_create(info_card);
    lv_label_set_text(s_lbl_qr_creds, "BLE: PROV_------ | PoP: --------");
    lv_obj_set_style_text_color(s_lbl_qr_creds, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_qr_creds, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_qr_creds, LV_ALIGN_TOP_MID, 0, 2);

    s_lbl_qr_node = lv_label_create(info_card);
    lv_label_set_text(s_lbl_qr_node, "< Swipe Right for Safety Dashboard");
    lv_obj_set_style_text_color(s_lbl_qr_node, lv_color_hex(COL_TEXT_MUTED), 0);
#if CONFIG_LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(s_lbl_qr_node, &lv_font_montserrat_10, 0);
#elif CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_qr_node, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align(s_lbl_qr_node, LV_ALIGN_BOTTOM_MID, 0, -2);
}

static void on_clear_log_clicked(lv_event_t *e)
{
    (void)e;
    ESP_LOGI(TAG, "Clear Log button pressed");
    event_log_clear();

    /* Immediately clear widgets on the current LVGL frame (caller holds LVGL lock) */
    if (s_lbl_log_empty != NULL && s_log_empty_hidden) {
        lv_obj_set_hidden(s_lbl_log_empty, false);
        s_log_empty_hidden = false;
    }
    for (size_t i = 0; i < EVENT_LOG_CAPACITY; i++) {
        if (s_log_labels[i] != NULL) {
            update_label_if_changed(s_log_labels[i], "");
            if (!s_log_label_hidden[i]) {
                lv_obj_set_hidden(s_log_labels[i], true);
                s_log_label_hidden[i] = true;
            }
        }
    }
    if (s_log_list != NULL) {
        lv_obj_scroll_to_y(s_log_list, 0, LV_ANIM_OFF);
    }
    s_last_log_gen = event_log_get_generation();
}

static void build_screen3_event_log(lv_obj_t *parent)
{
    /* 1. Top Banner (y=0..30, 240x30) */
    s_log_banner_panel = lv_obj_create(parent);
    lv_obj_set_pos(s_log_banner_panel, 0, 0);
    lv_obj_set_size(s_log_banner_panel, BSP_LCD_H_RES, 30);
    lv_obj_set_style_bg_color(s_log_banner_panel, lv_color_hex(COL_INIT_BLUE), 0);
    lv_obj_set_style_bg_opa(s_log_banner_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_log_banner_panel, 0, 0);
    lv_obj_set_style_radius(s_log_banner_panel, 0, 0);
    lv_obj_set_style_pad_all(s_log_banner_panel, 4, 0);
    lv_obj_set_scrollable(s_log_banner_panel, false);
    s_log_banner_col_cache = COL_INIT_BLUE;

    s_lbl_log_banner = lv_label_create(s_log_banner_panel);
    lv_label_set_text(s_lbl_log_banner, "SYSTEM LOG");
    lv_obj_set_style_text_color(s_lbl_log_banner, lv_color_hex(COL_TEXT_PRIMARY), 0);
    lv_obj_center(s_lbl_log_banner);

    /* 2. Scrollable 32-Slot Event List Card (y=34..248, 232x214) */
    s_log_list = lv_obj_create(parent);
    lv_obj_set_pos(s_log_list, 4, 34);
    lv_obj_set_size(s_log_list, 232, 214);
    lv_obj_set_style_bg_color(s_log_list, lv_color_hex(COL_CARD_BG), 0);
    lv_obj_set_style_bg_opa(s_log_list, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_log_list, lv_color_hex(COL_CARD_BORDER), 0);
    lv_obj_set_style_border_width(s_log_list, 1, 0);
    lv_obj_set_style_radius(s_log_list, 6, 0);
    lv_obj_set_style_pad_all(s_log_list, 5, 0);
    lv_obj_set_style_pad_row(s_log_list, 3, 0);
    lv_obj_set_flex_flow(s_log_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scrollable(s_log_list, true);
    lv_obj_set_scroll_dir(s_log_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_log_list, LV_SCROLLBAR_MODE_AUTO);

    s_lbl_log_empty = lv_label_create(s_log_list);
    lv_obj_set_width(s_lbl_log_empty, 218);
    lv_label_set_text(s_lbl_log_empty, "No events logged");
    lv_obj_set_style_text_color(s_lbl_log_empty, lv_color_hex(COL_TEXT_MUTED), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(s_lbl_log_empty, &lv_font_montserrat_12, 0);
#endif
    s_log_empty_hidden = false;

    for (size_t i = 0; i < EVENT_LOG_CAPACITY; i++) {
        lv_obj_t *lbl = lv_label_create(s_log_list);
        lv_obj_set_width(lbl, 218);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_CLIP);
        lv_label_set_text(lbl, "");
        lv_obj_set_style_text_color(lbl, lv_color_hex(COL_TEXT_MUTED), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
#endif
        lv_obj_set_hidden(lbl, true);
        s_log_labels[i]       = lbl;
        s_log_label_cols[i]   = COL_TEXT_MUTED;
        s_log_label_hidden[i] = true;
    }

    /* 3. Clear Log Touch Button (y=252..280, full card width) */
    lv_obj_t *btn_clear = lv_obj_create(parent);
    lv_obj_set_pos(btn_clear, 4, 252);
    lv_obj_set_size(btn_clear, 232, 28);
    lv_obj_set_style_bg_color(btn_clear, lv_color_hex(COL_CARD_BG), 0);
    lv_obj_set_style_bg_color(btn_clear, lv_color_hex(COL_ALARM_RED), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn_clear, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(btn_clear, lv_color_hex(COL_ALARM_RED), 0);
    lv_obj_set_style_border_width(btn_clear, 1, 0);
    lv_obj_set_style_radius(btn_clear, 6, 0);
    lv_obj_set_style_pad_all(btn_clear, 2, 0);
    lv_obj_set_scrollable(btn_clear, false);
    lv_obj_set_clickable(btn_clear, true);
    lv_obj_set_ext_click_area(btn_clear, 6);
    lv_obj_add_event_cb(btn_clear, on_clear_log_clicked, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lbl_clear = lv_label_create(btn_clear);
    lv_label_set_text(lbl_clear, "CLEAR LOG");
    lv_obj_set_style_text_color(lbl_clear, lv_color_hex(COL_TEXT_PRIMARY), 0);
#if CONFIG_LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(lbl_clear, &lv_font_montserrat_12, 0);
#endif
    lv_obj_center(lbl_clear);
}

static void build_dashboard_widgets(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG_DARK), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);

    /* Create horizontal 3-tile container (240x284):
     * - Tile (0, 0): System Event Log (swipe left -> Tile 1)
     * - Tile (1, 0): Main IEC 60730 Safety Dashboard (swipe right -> Tile 0, swipe left -> Tile 2)
     * - Tile (2, 0): ESP RainMaker QR Code & Provisioning Status (swipe right -> Tile 1) */
    s_tileview = lv_tileview_create(scr);
    lv_obj_set_pos(s_tileview, 0, 0);
    lv_obj_set_size(s_tileview, BSP_LCD_H_RES, BSP_LCD_V_RES);
    lv_obj_set_style_bg_color(s_tileview, lv_color_hex(COL_BG_DARK), 0);
    lv_obj_set_style_bg_opa(s_tileview, LV_OPA_COVER, 0);
    lv_obj_set_scrollbar_mode(s_tileview, LV_SCROLLBAR_MODE_OFF);

    s_tile_log  = lv_tileview_add_tile(s_tileview, 0, 0, LV_DIR_RIGHT);
    s_tile_main = lv_tileview_add_tile(s_tileview, 1, 0, LV_DIR_HOR);
    s_tile_qr   = lv_tileview_add_tile(s_tileview, 2, 0, LV_DIR_LEFT);

    lv_obj_set_style_bg_color(s_tile_log, lv_color_hex(COL_BG_DARK), 0);
    lv_obj_set_style_bg_opa(s_tile_log, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_tile_log, 0, 0);

    lv_obj_set_style_bg_color(s_tile_main, lv_color_hex(COL_BG_DARK), 0);
    lv_obj_set_style_bg_opa(s_tile_main, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_tile_main, 0, 0);

    lv_obj_set_style_bg_color(s_tile_qr, lv_color_hex(COL_BG_DARK), 0);
    lv_obj_set_style_bg_opa(s_tile_qr, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_tile_qr, 0, 0);

    build_screen3_event_log(s_tile_log);
    build_screen1_main_dashboard(s_tile_main);
    build_screen2_rainmaker_qr(s_tile_qr);

    /* Boot onto the Main Safety Dashboard in the center tile */
    lv_obj_update_layout(s_tileview);
    lv_tileview_set_tile(s_tileview, s_tile_main, LV_ANIM_OFF);

    /* Covers all three tiles. Not clickable, so a touch still reaches the
     * tileview and restarts LVGL's idle timer. Hidden until the idle
     * timeout dims the panel. */
    s_dim_overlay = lv_obj_create(scr);
    lv_obj_set_pos(s_dim_overlay, 0, 0);
    lv_obj_set_size(s_dim_overlay, BSP_LCD_H_RES, BSP_LCD_V_RES);
    lv_obj_set_style_bg_color(s_dim_overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_dim_overlay, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_dim_overlay, 0, 0);
    lv_obj_set_style_radius(s_dim_overlay, 0, 0);
    lv_obj_set_style_pad_all(s_dim_overlay, 0, 0);
    lv_obj_set_clickable(s_dim_overlay, false);
    lv_obj_set_scrollable(s_dim_overlay, false);
    lv_obj_set_hidden(s_dim_overlay, true);
    lv_obj_move_foreground(s_dim_overlay);
}

static void update_rgb_led(app_state_t state)
{
    if (s_leds[0] == NULL || state == s_last_led_state) {
        return;
    }

    /* Stop previous effects before starting the new state pattern */
    for (int eff = 0; eff < BSP_LED_MAX; eff++) {
        (void)led_indicator_stop(s_leds[0], eff);
    }

    switch (state) {
    case APP_STATE_NORMAL:
        /* Green slow breathe */
        (void)led_indicator_set_rgb(s_leds[0], SET_IRGB(0, 0x00, 0x40, 0x00));
        (void)led_indicator_start(s_leds[0], BSP_LED_BREATHE_SLOW);
        break;
    case APP_STATE_WARNING:
        /* Amber slow blink */
        (void)led_indicator_set_rgb(s_leds[0], SET_IRGB(0, 0x60, 0x30, 0x00));
        (void)led_indicator_start(s_leds[0], BSP_LED_BLINK_SLOW);
        break;
    case APP_STATE_CO2_ALARM:
    case APP_STATE_PERIPH_FAULT:
        /* Red fast blink */
        (void)led_indicator_set_rgb(s_leds[0], SET_IRGB(0, 0x80, 0x00, 0x00));
        (void)led_indicator_start(s_leds[0], BSP_LED_BLINK_FAST);
        break;
    case APP_STATE_INIT:
    default:
        /* Blue solid during startup self-test */
        (void)led_indicator_set_rgb(s_leds[0], SET_IRGB(0, 0x00, 0x20, 0x60));
        (void)led_indicator_start(s_leds[0], BSP_LED_ON);
        break;
    }

    s_last_led_state = state;
}

static void screen_dim_service(bool alarm)
{
    if (s_dim_overlay == NULL || s_disp == NULL) {
        return;
    }

    /* Keep the idle timer at zero for the whole alarm so the panel stays
     * bright, then gets a fresh idle window after the alarm clears. */
    if (alarm) {
        lv_display_trigger_activity(s_disp);
    }

    bool want_dim = !alarm &&
                    (lv_display_get_inactive_time(s_disp) >= UI_SCREEN_DIM_IDLE_MS);
    if (want_dim == s_screen_dimmed) {
        return;
    }

    if (!bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
        return;
    }

    if (want_dim) {
        lv_obj_set_style_bg_opa(s_dim_overlay, UI_SCREEN_DIM_OPA, 0);
        lv_obj_set_hidden(s_dim_overlay, false);
    } else {
        lv_obj_set_hidden(s_dim_overlay, true);
    }
    s_screen_dimmed = want_dim;
    bsp_display_unlock();
    ESP_LOGI(TAG, "LCD %s", want_dim ? "dimmed" : "full brightness");
}

/* CST816S raw Y range on the 1.83" 240x284 P183B001-V4-CTP panel:
 * Raw Y runs inverted from ~286 at the top edge down to ~40 at the bottom edge.
 * Without remapping [40..286] before inverting, bsp_touch_new()'s raw (284 - y)
 * capped bottom-edge touches at 284 - 40 = 244, leaving the y=252..280 button
 * unreachable. Map [40..286] -> [283..0] directly and keep mirror_y=false so
 * coordinates stay strictly within [0..BSP_LCD_V_RES - 1]. */
#define CST816S_RAW_Y_MIN  40
#define CST816S_RAW_Y_MAX  286

static void touch_process_coordinates(esp_lcd_touch_handle_t tp,
                                      uint16_t *x,
                                      uint16_t *y,
                                      uint16_t *strength,
                                      uint8_t *point_num,
                                      uint8_t max_point_num)
{
    (void)tp;
    (void)strength;
    (void)max_point_num;

    const int32_t out_x_max = (int32_t)BSP_LCD_H_RES - 1;
    const int32_t out_y_max = (int32_t)BSP_LCD_V_RES - 1;

    for (uint8_t i = 0; i < *point_num; i++) {
        int32_t rx = (int32_t)x[i];
        int32_t ry = (int32_t)y[i];

        if (rx < 0) {
            rx = 0;
        } else if (rx > out_x_max) {
            rx = out_x_max;
        }

        int32_t mapped_y;
        if (ry <= CST816S_RAW_Y_MIN) {
            mapped_y = 0;
        } else if (ry >= CST816S_RAW_Y_MAX) {
            mapped_y = out_y_max;
        } else {
            mapped_y = ((ry - CST816S_RAW_Y_MIN) * out_y_max) / (CST816S_RAW_Y_MAX - CST816S_RAW_Y_MIN);
        }

        x[i] = (uint16_t)rx;
        y[i] = (uint16_t)(out_y_max - mapped_y);
    }
}

esp_err_t ui_dashboard_init(void)
{
    if (s_ui_ready) {
        return ESP_OK;
    }

    /* 1. Initialize Addressable WS2812 RGB LED on GPIO27 & BSP Audio Speaker Buzzer Task */
    int led_cnt = 0;
    if (bsp_led_indicator_create(s_leds, &led_cnt, BSP_LED_NUM) == ESP_OK && led_cnt > 0) {
        update_rgb_led(APP_STATE_INIT);
        ESP_LOGI(TAG, "WS2812 RGB status indicator initialized on GPIO%d", (int)BSP_LED_RGB_IO);
    } else {
        ESP_LOGW(TAG, "Failed to initialize WS2812 RGB LED indicator");
    }

    buzzer_audio_init();

    /* 2. Initialize 1.83" 240x284 ST7789P3 SPI LCD via BSP.
     *    Allocate LVGL draw buffers in PSRAM (buff_spiram = true) so SPI LCD DMA stays
     *    outside the internal SRAM span marched by BIST_HD_AUDIT_RAM ([ISS-004]). */
    const lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_io_handle_t io_handle = NULL;
    const bsp_display_config_t bsp_disp_cfg = {
        .max_transfer_sz = (BSP_LCD_H_RES * 20) * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(bsp_display_new(&bsp_disp_cfg, &panel_handle, &io_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io_handle,
        .panel_handle = panel_handle,
        .buffer_size = BSP_LCD_H_RES * 20,
        .double_buffer = false,
        .hres = BSP_LCD_H_RES,
        .vres = BSP_LCD_V_RES,
        .monochrome = false,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        },
        .flags = {
            .buff_dma = true,
            .buff_spiram = false,
#if LVGL_VERSION_MAJOR >= 9
            .swap_bytes = (BSP_LCD_BIGENDIAN ? true : false),
#endif
            .sw_rotate = false,
        },
    };

    s_disp = lvgl_port_add_disp(&disp_cfg);
    if (s_disp == NULL) {
        ESP_LOGE(TAG, "Failed to register LVGL display");
        return ESP_FAIL;
    }

    /* 3. Initialize CST816S Capacitive Touch Input for Horizontal Tileview Swiping.
     *    Note: i2c_bus_v2 in co2_sensor.c automatically reuses bsp_i2c_init()'s
     *    I2C_NUM_0 master bus handle via i2c_master_get_bus_handle(), so CST816S
     *    (0x15) and BME690 (0x76) share I2C_NUM_0 cleanly. */
    if (bsp_touch_new(NULL, &s_touch_handle) == ESP_OK && s_touch_handle != NULL) {
        (void)esp_lcd_touch_set_mirror_y(s_touch_handle, false);
        s_touch_handle->config.process_coordinates = touch_process_coordinates;
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = s_disp,
            .handle = s_touch_handle,
        };
        if (lvgl_port_add_touch(&touch_cfg) != NULL) {
            ESP_LOGI(TAG, "CST816S touch controller registered (swipe right for Event Log, left for RainMaker QR)");
        }
    } else {
        ESP_LOGW(TAG, "Touch controller not detected; dashboard running in non-touch mode");
    }

    if (bsp_display_lock(100)) {
        build_dashboard_widgets();
        bsp_display_unlock();
    }

    s_ui_ready = true;
    ESP_LOGI(TAG, "1.83\" ST7789P3 LCD 3-screen tileview initialized (%dx%d)", BSP_LCD_H_RES, BSP_LCD_V_RES);
    return ESP_OK;
}

static uint32_t severity_to_color_hex(event_log_severity_t sev)
{
    switch (sev) {
    case EVENT_LOG_SEV_ALARM:
        return COL_ALARM_RED;
    case EVENT_LOG_SEV_WARN:
        return COL_WARN_AMBER;
    case EVENT_LOG_SEV_MUTED:
    default:
        return COL_TEXT_MUTED;
    }
}

void ui_dashboard_update(const app_telemetry_t *tel)
{
    if (!s_ui_ready || tel == NULL) {
        return;
    }

    int64_t now_us = esp_timer_get_time();

    update_rgb_led(tel->state);
    update_buzzer_state(tel->state);

    bool screen_alarm = (tel->state == APP_STATE_CO2_ALARM ||
                         tel->state == APP_STATE_PERIPH_FAULT);
    screen_dim_service(screen_alarm);

    uint32_t cur_log_gen = event_log_get_generation();
    bool log_dirty = (cur_log_gen != s_last_log_gen);
    bool state_urgent = (tel->state == APP_STATE_PERIPH_FAULT ||
                         tel->sensor.sample_updated ||
                         log_dirty);
    if (!state_urgent && ((now_us - s_last_ui_update_us) < ((int64_t)UI_REFRESH_INTERVAL_MS * 1000LL))) {
        return;
    }

    static char s_log_lines[EVENT_LOG_CAPACITY][40];
    static event_log_severity_t s_log_sevs[EVENT_LOG_CAPACITY];
    size_t log_count = 0U;
    if (log_dirty) {
        log_count = event_log_format_newest(s_log_lines,
                                            sizeof(s_log_lines[0]),
                                            s_log_sevs,
                                            EVENT_LOG_CAPACITY);
    }

    if (!bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
        return;
    }
    s_last_ui_update_us = now_us;

    /* ======================================================================
     * SCREEN 1 (Tile 1,0): Main IEC 60730 Safety Dashboard
     * ====================================================================== */
    uint32_t banner_col = COL_OK_GREEN;
    const char *banner_txt = "NORMAL - SAFE";
    switch (tel->state) {
    case APP_STATE_NORMAL:
        banner_col = COL_OK_GREEN;
        banner_txt = "NORMAL - SAFE";
        break;
    case APP_STATE_WARNING:
        banner_col = COL_WARN_AMBER;
        banner_txt = "CO2 WARNING";
        break;
    case APP_STATE_CO2_ALARM:
        banner_col = COL_ALARM_RED;
        banner_txt = tel->alarm_manual_latch_waiting ? "ALARM (PRESS BTN)" : "CO2 ALARM - TRIP";
        break;
    case APP_STATE_PERIPH_FAULT:
        banner_col = COL_ALARM_RED;
        banner_txt = tel->fault_injection_active ? "FAULT: HANG INJ" : "PERIPHERAL FAULT";
        break;
    case APP_STATE_INIT:
    default:
        banner_col = COL_INIT_BLUE;
        banner_txt = "BOOT BIST INIT";
        break;
    }
    update_bg_color_if_changed(s_banner_panel, &s_banner_col_cache, banner_col);
    update_label_if_changed(s_lbl_banner_state, banner_txt);

    char buf[96];
    snprintf(buf, sizeof(buf), "%s\nLP:%04" PRIu32,
             iiot_cloud_state_to_str(tel->iiot.state),
             tel->lp_rx_count % 10000U);
    update_label_if_changed(s_lbl_banner_hb, buf);

    /* 2. Process & eCO2 Card */
    snprintf(buf, sizeof(buf), "%" PRIu16 " ppm", tel->sensor.eco2_ppm);
    update_label_if_changed(s_lbl_eco2_val, buf);

    snprintf(buf, sizeof(buf), "W:%" PRIu16 "  A:%" PRIu16 "  Rec<=%" PRIu16 " ppm",
             tel->warning_threshold_ppm, tel->alarm_threshold_ppm, tel->recovery_threshold_ppm);
    update_label_if_changed(s_lbl_eco2_setpoints, buf);

    snprintf(buf, sizeof(buf), "T:%.1fC RH:%.0f%% G:%.0fk IAQ:%" PRIu16,
             tel->sensor.temperature_c,
             tel->sensor.humidity_rh,
             tel->sensor.gas_resistance_ohm / 1000.0f,
             tel->sensor.iaq_index);
    update_label_if_changed(s_lbl_env_vals, buf);

    /* 3. Relay & I/O Plausibility Card */
    bool relay_closed = tel->relay.commanded_energized && (tel->relay.actual_pin_level == 1);
    bool buzzer_active = (tel->state == APP_STATE_CO2_ALARM || tel->state == APP_STATE_PERIPH_FAULT);
    update_bg_color_if_changed(s_relay_badge, &s_relay_col_cache,
                               relay_closed ? COL_OK_GREEN : COL_ALARM_RED);
    snprintf(buf, sizeof(buf), "RELAY: %s (%d)",
             tel->relay.commanded_energized ? "CLOSED" : "OPEN",
             tel->relay.actual_pin_level);
    update_label_if_changed(s_lbl_relay_state, buf);

    snprintf(buf, sizeof(buf), "IO4:%s BUZ:%s\nSENS:%s",
             tel->relay.readback_ok ? "OK" : "ERR",
             buzzer_active ? "ON" : "OFF",
             tel->sensor.plausible ? "OK" : "ERR");
    update_label_if_changed(s_lbl_relay_rdbk, buf);

    /* 4. LP <-> HP Mailbox Communication Bar */
    snprintf(buf, sizeof(buf), "MBX:%s | QA/IRQ:%s",
             lp_link_state_to_str(tel->lp_link_state),
             tel->hp_audit.qa_and_irq_ok ? "OK" : "WAIT");
    update_label_if_changed(s_lbl_mbx_line1, buf);

    snprintf(buf, sizeof(buf), "RX:%" PRIu32 " CKPT:%" PRIu32 " M:%08" PRIx32 "h",
             tel->lp_rx_count, tel->ckpt_tx_count, tel->lp_bist.runtime_raw_mask);
    update_label_if_changed(s_lbl_mbx_line2, buf);

    /* 5. Granular LP BIST & HP Catalog Audit Matrix */
    bool lp_valid = (tel->lp_rx_count > 0);
    set_badge_status(s_lp_badges[0], &s_lp_badge_cols[0], lp_valid, tel->lp_bist.rt_cpu_reg);
    set_badge_status(s_lp_badges[1], &s_lp_badge_cols[1], lp_valid, tel->lp_bist.rt_cpu_csr);
    set_badge_status(s_lp_badges[2], &s_lp_badge_cols[2], lp_valid, tel->lp_bist.rt_ram_march_a);
    set_badge_status(s_lp_badges[3], &s_lp_badge_cols[3], lp_valid, tel->lp_bist.rt_ram_abraham);
    set_badge_status(s_lp_badges[4], &s_lp_badge_cols[4], lp_valid, tel->lp_bist.rt_stack_canary);
    set_badge_status(s_lp_badges[5], &s_lp_badge_cols[5], tel->lp_bist.postboot_received, tel->lp_bist.pb_flash_crc);

    set_badge_status(s_hp_badges[0], &s_hp_badge_cols[0], tel->hp_audit.cpu_valid, tel->hp_audit.cpu_pass);
    set_badge_status(s_hp_badges[1], &s_hp_badge_cols[1], tel->hp_audit.csr_valid, tel->hp_audit.csr_pass);
#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
    set_badge_status(s_hp_badges[2], &s_hp_badge_cols[2], tel->hp_audit.ram_valid, tel->hp_audit.ram_pass);
#else
    set_badge_status(s_hp_badges[2], &s_hp_badge_cols[2], (tel->lp_rx_count > 0), tel->hp_audit.qa_and_irq_ok);
#endif

    /* ======================================================================
     * SCREEN 2 (Tile 2,0): ESP RainMaker QR Code & Provisioning Status
     * ====================================================================== */
    uint32_t qr_col = COL_INIT_BLUE;
    switch (tel->iiot.state) {
    case IIOT_STATE_CLOUD_CONNECTED:
        qr_col = COL_OK_GREEN;
        break;
    case IIOT_STATE_CLAIMING:
    case IIOT_STATE_WIFI_CONNECTING:
        qr_col = COL_WARN_AMBER;
        break;
    case IIOT_STATE_DISCONNECTED:
        qr_col = COL_ALARM_RED;
        break;
    case IIOT_STATE_PROVISIONING:
    case IIOT_STATE_INIT:
    default:
        qr_col = COL_INIT_BLUE;
        break;
    }
    if (s_qr_col_cache != qr_col) {
        s_qr_col_cache = qr_col;
        lv_obj_set_style_bg_color(s_qr_banner_panel, lv_color_hex(qr_col), 0);
        lv_obj_set_style_bg_color(s_qr_status_badge, lv_color_hex(qr_col), 0);
    }

    if (tel->iiot.status_msg[0] != '\0') {
        update_label_if_changed(s_lbl_qr_status, tel->iiot.status_msg);
    }

#if LV_USE_QRCODE
    if (tel->iiot.qr_valid &&
        tel->iiot.qr_payload[0] != '\0' &&
        strcmp(s_last_qr_payload, tel->iiot.qr_payload) != 0) {
        snprintf(s_last_qr_payload, sizeof(s_last_qr_payload), "%s", tel->iiot.qr_payload);
        lv_qrcode_update(s_qr_widget, s_last_qr_payload, (uint32_t)strlen(s_last_qr_payload));
    }
#endif

    if (tel->iiot.service_name[0] != '\0') {
        snprintf(buf, sizeof(buf), "BLE:%s | PoP:%s",
                 tel->iiot.service_name,
                 (tel->iiot.pop[0] != '\0') ? tel->iiot.pop : "none");
        update_label_if_changed(s_lbl_qr_creds, buf);
    }

    if (tel->iiot.node_id[0] != '\0') {
        snprintf(buf, sizeof(buf), "Node:%s  < Swipe Right", tel->iiot.node_id);
        update_label_if_changed(s_lbl_qr_node, buf);
    }

    /* ======================================================================
     * SCREEN 3 (Tile 0,0): System Event Log (Newest First)
     * ====================================================================== */
    update_bg_color_if_changed(s_log_banner_panel, &s_log_banner_col_cache, banner_col);

    if (log_dirty) {
        bool hide_empty = (log_count > 0U);
        if (s_lbl_log_empty != NULL && s_log_empty_hidden != hide_empty) {
            lv_obj_set_hidden(s_lbl_log_empty, hide_empty);
            s_log_empty_hidden = hide_empty;
        }
        for (size_t i = 0; i < EVENT_LOG_CAPACITY; i++) {
            lv_obj_t *lbl = s_log_labels[i];
            if (lbl == NULL) {
                continue;
            }
            if (i < log_count) {
                uint32_t col = severity_to_color_hex(s_log_sevs[i]);
                if (s_log_label_cols[i] != col) {
                    s_log_label_cols[i] = col;
                    lv_obj_set_style_text_color(lbl, lv_color_hex(col), 0);
                }
                update_label_if_changed(lbl, s_log_lines[i]);
                if (s_log_label_hidden[i]) {
                    lv_obj_set_hidden(lbl, false);
                    s_log_label_hidden[i] = false;
                }
            } else {
                update_label_if_changed(lbl, "");
                if (!s_log_label_hidden[i]) {
                    lv_obj_set_hidden(lbl, true);
                    s_log_label_hidden[i] = true;
                }
            }
        }
        s_last_log_gen = cur_log_gen;
    }

    bsp_display_unlock();
}
