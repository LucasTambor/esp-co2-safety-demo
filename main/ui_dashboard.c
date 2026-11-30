/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ui_dashboard.h"
#include "co2_sensor.h"
#include "event_log.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"
#include "bsp/esp_sensairshuttle.h"
#include "bsp/display.h"
#include "bsp/touch.h"
#include "esp_codec_dev.h"
#include "lvgl.h"
#include "esp_lvgl_port.h"
#include "esp_lvgl_port_touch.h"

#ifndef CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC
#define CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC 20
#endif

static const char *TAG = "ui_dash";

/* Minimum interval between full LVGL widget text updates (ms) */
#define UI_REFRESH_INTERVAL_MS     200U
#define UI_LOCK_TIMEOUT_MS         5U
#define UI_SCREEN_IDLE_SLEEP_MS    ((uint32_t)CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC * 1000U)
#define LCD_WAKE_RAIL_SETTLE_US    20000LL
#define LCD_WAKE_SWRESET_WAIT_US   20000LL
#define LCD_WAKE_SLPOUT_WAIT_US    120000LL
#define ST7789_CMD_RAMCTRL_REG     0xB0U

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
static volatile app_state_t s_buzzer_target_state = APP_STATE_INIT;
static TaskHandle_t s_buzzer_task_handle = NULL;

typedef enum {
    LCD_PWR_ACTIVE = 0,       /* Panel ON, LVGL tick + CST816S touch active */
    LCD_PWR_SLEEPING,         /* lvgl_port_stop + ST7789 SLPIN/DISPOFF (+ Q2 off if FFI-safe) */
    LCD_PWR_WAKE_RAIL_WAIT,   /* Q2 re-enabled; non-blocking 20 ms rail settle */
    LCD_PWR_WAKE_RST_WAIT,    /* SWRESET (0x01) sent; non-blocking 20 ms wait */
    LCD_PWR_WAKE_SLPOUT_WAIT, /* SLPOUT (0x11) sent; non-blocking 120 ms charge-pump wait */
} lcd_pwr_state_t;

static esp_codec_dev_handle_t s_spk_codec = NULL;
static int16_t s_buzzer_tone_pcm[BUZZER_CHUNK_SAMPLES];
static int16_t s_buzzer_tx_pcm[BUZZER_CHUNK_SAMPLES];
static lv_display_t *s_disp = NULL;
static esp_lcd_panel_handle_t s_panel_handle = NULL;
static esp_lcd_panel_io_handle_t s_io_handle = NULL;
static esp_lcd_touch_handle_t s_touch_handle = NULL;
static lv_obj_t *s_sleep_blackout = NULL;
static lcd_pwr_state_t s_lcd_pwr_state = LCD_PWR_ACTIVE;
static int64_t s_lcd_wake_step_us = 0;
static bool s_lcd_rail_gated = false;
static bool s_lcd_rail_gate_unsafe = false;
static bool s_lcd_needs_reinit = false;
static volatile bool s_wake_requested = false;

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

static void buzzer_write_silence_chunk(void)
{
    memset(s_buzzer_tx_pcm, 0, sizeof(s_buzzer_tx_pcm));
    (void)esp_codec_dev_write(s_spk_codec, s_buzzer_tx_pcm, sizeof(s_buzzer_tx_pcm));
}

static void buzzer_write_tone_chunk(void)
{
    /* Copy immutable tone template into scratch TX buffer because esp_codec_dev
     * software volume processing scales the passed buffer in-place during fade-in. */
    memcpy(s_buzzer_tx_pcm, s_buzzer_tone_pcm, sizeof(s_buzzer_tx_pcm));
    (void)esp_codec_dev_write(s_spk_codec, s_buzzer_tx_pcm, sizeof(s_buzzer_tx_pcm));
}

static void buzzer_audio_task(void *arg)
{
    (void)arg;
    bool codec_opened = false;
    bool pa_enabled = false;

    while (1) {
        app_state_t st = s_buzzer_target_state;

        if (st != APP_STATE_CO2_ALARM && st != APP_STATE_PERIPH_FAULT) {
            if (codec_opened) {
                buzzer_write_silence_chunk();
            }
            if (pa_enabled) {
                (void)gpio_set_level(BSP_SPEAKER_EN, 0);
                pa_enabled = false;
                if (gpio_get_level(BSP_SPEAKER_EN) != 0) {
                    ESP_LOGE(TAG, "PA_CTL readback mismatch on GPIO%d (expected LOW/0)",
                             (int)BSP_SPEAKER_EN);
                }
            }
            if (codec_opened) {
                /* Close I2S0 PDM TX channel when silent to stop continuous 2.82 MHz
                 * circular GDMA streaming and release ESP_PM_APB_FREQ_MAX lock. */
                (void)esp_codec_dev_close(s_spk_codec);
                codec_opened = false;
            }
            /* Park task indefinitely (0% CPU usage, zero wakeups) until
             * ui_dashboard_update() triggers xTaskNotifyGive() on alarm/fault entry. */
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        if (!codec_opened) {
            esp_codec_dev_sample_info_t fs = {
                .sample_rate = BUZZER_SAMPLE_RATE_HZ,
                .channel = 1,
                .bits_per_sample = 16,
            };
            int open_ret = esp_codec_dev_open(s_spk_codec, &fs);
            if (open_ret != ESP_CODEC_DEV_OK) {
                ESP_LOGE(TAG, "esp_codec_dev_open failed on alarm wake: %d", open_ret);
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            (void)esp_codec_dev_set_out_vol(s_spk_codec, 100);
            codec_opened = true;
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
            buzzer_write_tone_chunk();
        }

        /* Flush two silent chunks into the I2S PDM TX DMA ring buffer so it
         * zeroes out cleanly between beeps instead of repeating the last DMA descriptor */
        buzzer_write_silence_chunk();
        buzzer_write_silence_chunk();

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
    memset(s_buzzer_tx_pcm, 0, sizeof(s_buzzer_tx_pcm));

    s_spk_codec = bsp_audio_codec_speaker_init();
    if (s_spk_codec == NULL) {
        ESP_LOGW(TAG, "Failed to initialize BSP speaker codec");
        return;
    }

    /* Enable input + output buffer on BSP_SPEAKER_EN (PA_CTL = GPIO1) and force
     * LOW immediately (bsp_audio_codec_speaker_init drives it HIGH) so gpio_get_level()
     * verifies physical pad state (IEC 60730 H.2.18.12 / [PROD-GAP-6] / SR-13)
     * with zero startup pop and zero GPIO conflict logs. */
    (void)gpio_set_direction(BSP_SPEAKER_EN, GPIO_MODE_INPUT_OUTPUT);
    (void)gpio_set_level(BSP_SPEAKER_EN, 0);

    /* Prime software volume block once at startup (avoiding runtime heap allocs
     * per MISRA-C Dir 4.12), then immediately close the codec so i2s_channel_disable()
     * stops continuous 2.82 MHz PDM GDMA and releases ESP_PM_APB_FREQ_MAX while idle. */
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
    (void)esp_codec_dev_set_out_vol(s_spk_codec, 100);
    (void)esp_codec_dev_close(s_spk_codec);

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

    ESP_LOGI(TAG, "On-demand BSP Speaker buzzer task ready (I2S0 closed while idle)");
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

    /* Full-black sleep screen used when CST816S touch is attached on shared I2C0
     * (keeping LCD_3V3 powered for I2C0 FFI while IPS shutters block backlight
     * and lvgl_port_stop() halts LVGL + touch I2C0 polling). */
    s_sleep_blackout = lv_obj_create(scr);
    lv_obj_set_pos(s_sleep_blackout, 0, 0);
    lv_obj_set_size(s_sleep_blackout, BSP_LCD_H_RES, BSP_LCD_V_RES);
    lv_obj_set_style_bg_color(s_sleep_blackout, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_sleep_blackout, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_sleep_blackout, 0, 0);
    lv_obj_set_style_radius(s_sleep_blackout, 0, 0);
    lv_obj_set_style_pad_all(s_sleep_blackout, 0, 0);
    lv_obj_set_clickable(s_sleep_blackout, false);
    lv_obj_set_scrollable(s_sleep_blackout, false);
    lv_obj_set_hidden(s_sleep_blackout, true);
    lv_obj_move_foreground(s_sleep_blackout);
}

void ui_dashboard_notify_activity(void)
{
    s_wake_requested = true;
}

static void lcd_power_service(app_state_t state, int64_t now_us)
{
    if (s_disp == NULL || s_panel_handle == NULL || s_io_handle == NULL) {
        return;
    }

    /* Any non-NORMAL state (INIT, WARNING, CO2_ALARM, PERIPH_FAULT) forces the
     * LCD awake (and powers Q2 AUDIO_3V3 + LCD_3V3 before the buzzer starts). */
    bool must_stay_awake = (state != APP_STATE_NORMAL);
    bool user_wake = s_wake_requested;

    if (s_lcd_pwr_state == LCD_PWR_ACTIVE) {
        if (must_stay_awake || user_wake) {
            s_wake_requested = false;
            if (bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
                lv_display_trigger_activity(s_disp);
                bsp_display_unlock();
            }
            return;
        }

        if (!bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
            return;
        }
        uint32_t inactive_ms = lv_display_get_inactive_time(s_disp);
        if (inactive_ms < UI_SCREEN_IDLE_SLEEP_MS) {
            bsp_display_unlock();
            return;
        }

        if (s_lcd_rail_gate_unsafe) {
            /* V1.0 FFI Mode (CST816S attached on shared I2C_NUM_0):
             * Keep Q2 (LCD_3V3) at 3.3V so CST816S never enters parasitic-powered
             * brownout on SDA/SCL (which corrupts un-CRC'd BME690 gas bytes 10-25s
             * after rail-off; see [ISS-029]). Flush a pure-black IPS frame first so
             * the screen looks off without ST7789 SLPIN white-out, then stop LVGL
             * and CST816S I2C0 polling completely. */
            if (s_sleep_blackout != NULL) {
                lv_obj_set_hidden(s_sleep_blackout, false);
                lv_refr_now(s_disp);
            }
            (void)lvgl_port_stop();
            bsp_display_unlock();
            s_lcd_rail_gated = false;
            s_lcd_pwr_state = LCD_PWR_SLEEPING;
            ESP_LOGI(TAG, "LCD idle sleep: blackout + LVGL & touch I2C0 stopped (Q2 kept ON to protect shared I2C0 FFI)");
            return;
        }

        /* Headless / No-CST816S Mode: stop LVGL, send ST7789 DISPOFF+SLPIN, and
         * cut Q2 (LCD_3V3) completely (~28 mA saved). */
        (void)lvgl_port_stop();
        (void)esp_lcd_panel_disp_on_off(s_panel_handle, false);
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SLPIN, NULL, 0);
        bsp_display_unlock();

        s_lcd_rail_gated = false;
        (void)gpio_set_level(BSP_LCD_EN, 1);
        esp_rom_delay_us(2000U);
        if (co2_sensor_check_bus_health()) {
            s_lcd_rail_gated = true;
            ESP_LOGI(TAG, "LCD idle sleep: Q2 backlight rail OFF, LVGL stopped (headless I2C0 FFI PASS)");
        } else {
            (void)gpio_set_level(BSP_LCD_EN, 0);
            esp_rom_delay_us(3000U);
            s_lcd_rail_gate_unsafe = true;
            s_lcd_needs_reinit = true;
            ESP_LOGW(TAG, "LCD idle sleep: Q2 rail gate affected I2C0 -> restored Q2 in <5ms");
        }

        s_lcd_pwr_state = LCD_PWR_SLEEPING;
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_SLEEPING) {
        if (!must_stay_awake && !user_wake) {
            return;
        }
        s_wake_requested = false;

        if (s_lcd_rail_gated) {
            /* Restore Q2 (LCD_3V3 + AUDIO_3V3, active-LOW GPIO5 = 0) immediately */
            (void)gpio_set_level(BSP_LCD_EN, 0);
            s_lcd_rail_gated = false;
            s_lcd_needs_reinit = true;
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RAIL_WAIT;
        } else if (s_lcd_needs_reinit) {
            (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SWRESET, NULL, 0);
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RST_WAIT;
        } else {
            /* Instant wake from V1.0 FFI blackout sleep (Q2 & ST7789 stayed initialized) */
            if (!bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
                s_wake_requested = true;
                return;
            }
            if (s_sleep_blackout != NULL) {
                lv_obj_set_hidden(s_sleep_blackout, true);
            }
            (void)lvgl_port_resume();
            lv_display_trigger_activity(s_disp);
            lv_obj_invalidate(lv_screen_active());
            (void)lvgl_port_task_wake(LVGL_PORT_EVENT_DISPLAY, NULL);
            s_lcd_pwr_state = LCD_PWR_ACTIVE;
            s_last_ui_update_us = 0;
            bsp_display_unlock();
            ESP_LOGI(TAG, "LCD awake and active");
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_RAIL_WAIT) {
        if ((now_us - s_lcd_wake_step_us) >= LCD_WAKE_RAIL_SETTLE_US) {
            (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SWRESET, NULL, 0);
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RST_WAIT;
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_RST_WAIT) {
        if ((now_us - s_lcd_wake_step_us) >= LCD_WAKE_SWRESET_WAIT_US) {
            (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SLPOUT, NULL, 0);
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_SLPOUT_WAIT;
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_SLPOUT_WAIT) {
        if ((now_us - s_lcd_wake_step_us) < LCD_WAKE_SLPOUT_WAIT_US) {
            return;
        }
        if (!bsp_display_lock(UI_LOCK_TIMEOUT_MS)) {
            return;
        }

        if (s_lcd_needs_reinit) {
            const uint8_t madctl = 0x00U;
            const uint8_t colmod = 0x55U;
            const uint8_t ramctl[2] = { 0x00U, 0xF0U };
            (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_MADCTL, &madctl, 1);
            (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_COLMOD, &colmod, 1);
            (void)esp_lcd_panel_io_tx_param(s_io_handle, ST7789_CMD_RAMCTRL_REG, ramctl, sizeof(ramctl));
            (void)esp_lcd_panel_invert_color(s_panel_handle, true);
            s_lcd_needs_reinit = false;
        }

        (void)esp_lcd_panel_disp_on_off(s_panel_handle, true);
        (void)lvgl_port_resume();
        lv_display_trigger_activity(s_disp);
        lv_obj_invalidate(lv_screen_active());
        (void)lvgl_port_task_wake(LVGL_PORT_EVENT_DISPLAY, NULL);
        s_lcd_pwr_state = LCD_PWR_ACTIVE;
        s_last_ui_update_us = 0;
        bsp_display_unlock();
        ESP_LOGI(TAG, "LCD awake and active");
    }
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

    /* 1. Initialize on-demand BSP Audio Speaker Buzzer Task (I2S0 closed while idle) */
    buzzer_audio_init();

    /* 2. Initialize 1.83" 240x284 ST7789P3 SPI LCD via BSP.
     *    Use 10 ms LVGL tick (100 Hz, aligned with FreeRTOS tick) and 2000 ms max
     *    task sleep so tickless WFI stays quiescent when idle or stopped. */
    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.timer_period_ms = 10;
    lvgl_cfg.task_max_sleep_ms = 2000;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    const bsp_display_config_t bsp_disp_cfg = {
        .max_transfer_sz = (BSP_LCD_H_RES * 20) * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(bsp_display_new(&bsp_disp_cfg, &s_panel_handle, &s_io_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel_handle, true));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = s_io_handle,
        .panel_handle = s_panel_handle,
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
            /* On V1.0 hardware (HW-IMP-5), CST816S shares I2C_NUM_0 (GPIO2/3) with
             * BME690 while CST816S VDD is powered by Q2 (LCD_3V3). Cutting Q2 lets
             * LCD_3V3 bleed slowly into CST816S brownout (~1.5V after 10-25s),
             * glitching un-CRC'd BME690 I2C reads. Latch Q2 ON when CST816S is present. */
            s_lcd_rail_gate_unsafe = true;
            ESP_LOGI(TAG, "CST816S touch registered on shared I2C0 (Q2 kept ON in sleep to protect BME690 FFI)");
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

    /* Run LCD power state machine BEFORE update_buzzer_state() so if Q2 (which
     * supplies both LCD_3V3 and AUDIO_3V3 on V1.0) was gated off, Q2 is restored
     * immediately before the NS4150B speaker amplifier wakes for an alarm. */
    lcd_power_service(tel->state, now_us);
    update_buzzer_state(tel->state);

    if (s_lcd_pwr_state != LCD_PWR_ACTIVE) {
        return;
    }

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
