/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ui_dashboard.h"
#include "co2_sensor.h"
#include "event_log.h"
#include "display_hal.h"
#include "ui_core.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_codec_dev.h"
#include "esp_gsp_esp_lcd.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "bsp/esp_sensairshuttle.h"
#include "bsp/display.h"

#ifndef CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC
#define CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC 20
#endif

static const char *TAG = "ui_dash";

/* QM HMI Task Priorities & Timing (strictly below main_task priority 10):
 *  - GSP Render Task: priority 4 (PSRAM stack)
 *  - Buzzer Task    : priority 4 (parked when silent)
 *  - HMI App Worker : priority 3 (PSRAM stack, owns formatting, QR, & pause/resume) */
#define GSP_RENDER_TASK_PRIO       4U
#define HMI_WORKER_TASK_PRIO       3U
#define HMI_WORKER_TASK_STACK      6144U
#define UI_REFRESH_INTERVAL_US     200000LL
#define UI_SCREEN_IDLE_SLEEP_US    ((int64_t)CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC * 1000000LL)
#define LCD_WAKE_RAIL_SETTLE_US    20000LL
#define LCD_WAKE_SWRESET_WAIT_US   20000LL
#define LCD_WAKE_SLPOUT_WAIT_US    120000LL
#define GSP_BLACKOUT_FLUSH_MS      150U
#define GSP_PAUSE_TIMEOUT_MS       250U

/* Dedicated Audible Buzzer Task Configuration (using bsp_audio.c):
 * Streams continuous 44.1 kHz 16-bit mono PCM buffers to the I2S PDM TX DMA
 * driver during the "ON" phase of each alarm beep and disables the PA during
 * the "OFF" phase, completely decoupled from the safety control loop. */
#define BUZZER_SAMPLE_RATE_HZ      44100U
#define BUZZER_CHUNK_SAMPLES       1024U   /* ~23.2 ms per DMA write at 44.1 kHz */
#define BUZZER_HALF_PERIOD         9U      /* 44100 / (2 * 9) = 2450 Hz resonant frequency */
#define BUZZER_AMPLITUDE           28000
#define BUZZER_TASK_STACK          3072U
#define BUZZER_TASK_PRIO           4U

typedef enum {
    LCD_PWR_ACTIVE = 0,       /* Panel ON, ESP-GSP render + CST816S touch active */
    LCD_PWR_SLEEPING,         /* esp_gsp_esp_lcd_pause (+ ST7789 SLPIN / Q2 off if FFI-safe) */
    LCD_PWR_WAKE_RAIL_WAIT,   /* Q2 re-enabled; non-blocking 20 ms rail settle */
    LCD_PWR_WAKE_RST_WAIT,    /* SWRESET (0x01) sent; non-blocking 20 ms wait */
    LCD_PWR_WAKE_SLPOUT_WAIT, /* SLPOUT (0x11) sent; non-blocking 120 ms charge-pump wait */
} lcd_pwr_state_t;

typedef struct {
    ui_core_t             core;
    char                  log_lines[EVENT_LOG_CAPACITY][40];
    event_log_severity_t  log_sevs[EVENT_LOG_CAPACITY];
} hmi_runtime_t;

static bool s_ui_ready = false;
static esp_gsp_handle_t s_ui = NULL;
static esp_gsp_esp_lcd_pause_t *s_pause_token = NULL;
static hmi_runtime_t *s_rt = NULL;
static esp_gsp_err_t s_prepare_err = ESP_GSP_OK;

static TaskHandle_t s_worker_task_handle = NULL;
static atomic_bool s_worker_stop = false;
static atomic_bool s_worker_running = false;
static atomic_bool s_wake_requested = false;

/* Wait-free telemetry handoff from main_task (prio 10) to hmi_worker (prio 3) */
static portMUX_TYPE s_tel_mux = portMUX_INITIALIZER_UNLOCKED;
static app_telemetry_t s_latest_tel = {0};
static uint32_t s_tel_write_seq = 0U;
static bool s_tel_has_sample_edge = false;

/* LCD idle-sleep state owned exclusively by hmi_worker (application task context) */
static lcd_pwr_state_t s_lcd_pwr_state = LCD_PWR_ACTIVE;
static int64_t s_last_activity_us = 0;
static int64_t s_last_ui_update_us = 0;
static int64_t s_lcd_wake_step_us = 0;
static bool s_lcd_rail_gated = false;
static bool s_lcd_rail_gate_unsafe = false;
static bool s_lcd_needs_reinit = false;
static uint32_t s_last_log_gen = 0U;

/* Audible alarm speaker state */
static volatile app_state_t s_buzzer_target_state = APP_STATE_INIT;
static TaskHandle_t s_buzzer_task_handle = NULL;
static esp_codec_dev_handle_t s_spk_codec = NULL;
static int16_t s_buzzer_tone_pcm[BUZZER_CHUNK_SAMPLES];
static int16_t s_buzzer_tx_pcm[BUZZER_CHUNK_SAMPLES];

/* ==========================================================================
 * On-Demand Audible Alarm Speaker Task (Unchanged Safety / Power Behavior)
 * ========================================================================== */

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
             * update_buzzer_state() triggers xTaskNotifyGive() on alarm/fault entry. */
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

/* ==========================================================================
 * QM HMI Application Worker & Non-Blocking LCD Power Service
 * ========================================================================== */

static void wake_hmi_worker(void *ctx)
{
    (void)ctx;
    TaskHandle_t t = s_worker_task_handle;
    if (t != NULL) {
        xTaskNotifyGive(t);
    }
}

static void ui_prepare_cb(esp_gsp_handle_t gsp, void *user_ctx)
{
    (void)user_ctx;
#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
    const bool hp_ram_audit = true;
#else
    const bool hp_ram_audit = false;
#endif
    s_prepare_err = ui_core_init(&s_rt->core, gsp, hp_ram_audit, wake_hmi_worker, NULL);
}

static void lcd_power_service(app_state_t state, int64_t now_us)
{
    if (s_rt == NULL) {
        return;
    }

    /* Any non-NORMAL state (INIT, WARNING, CO2_ALARM, PERIPH_FAULT) forces the
     * LCD awake (and powers Q2 AUDIO_3V3 + LCD_3V3 before the buzzer starts). */
    const bool must_stay_awake = (state != APP_STATE_NORMAL);
    const bool user_wake = atomic_exchange_explicit(&s_wake_requested, false, memory_order_acq_rel);
    const bool touch_active = ui_core_take_touch_activity(&s_rt->core);

    if (must_stay_awake || user_wake || touch_active) {
        s_last_activity_us = now_us;
    }

    if (s_lcd_pwr_state == LCD_PWR_ACTIVE) {
        if (must_stay_awake || user_wake || touch_active) {
            return;
        }
        if ((now_us - s_last_activity_us) < UI_SCREEN_IDLE_SLEEP_US) {
            return;
        }

        if (s_lcd_rail_gate_unsafe) {
            /* Shared I2C_NUM_0 mode (CST816S attached):
             * Keep Q2 (LCD_3V3) at 3.3V so CST816S does not enter parasitic-powered
             * brownout on SDA/SCL. Flush a pure-black IPS frame first, then pause
             * ESP-GSP so both rendering and CST816S I2C0 polling halt completely. */
            ui_core_set_sleep_blackout(&s_rt->core, true);
            (void)esp_gsp_flush(s_ui, GSP_BLACKOUT_FLUSH_MS);

            esp_err_t perr = esp_gsp_esp_lcd_pause(s_ui, GSP_PAUSE_TIMEOUT_MS, &s_pause_token);
            if (perr != ESP_OK && s_pause_token == NULL) {
                ui_core_set_sleep_blackout(&s_rt->core, false);
                return;
            }
            s_lcd_rail_gated = false;
            s_lcd_pwr_state = LCD_PWR_SLEEPING;
            ESP_LOGI(TAG, "LCD idle sleep: blackout + ESP-GSP & touch I2C0 paused (Q2 kept ON to protect shared I2C0 FFI)");
            return;
        }

        /* Headless / No-CST816S Mode: pause ESP-GSP, send ST7789 DISPOFF+SLPIN,
         * and cut Q2 (LCD_3V3) if shared I2C0 bus health probe passes (~28 mA saved). */
        esp_err_t perr = esp_gsp_esp_lcd_pause(s_ui, GSP_PAUSE_TIMEOUT_MS, &s_pause_token);
        if (perr != ESP_OK && s_pause_token == NULL) {
            return;
        }
        display_hal_panel_sleep();

        s_lcd_rail_gated = false;
        display_hal_rail_set(false);
        esp_rom_delay_us(2000U);
        if (co2_sensor_check_bus_health()) {
            s_lcd_rail_gated = true;
            ESP_LOGI(TAG, "LCD idle sleep: Q2 backlight rail OFF, ESP-GSP paused (headless I2C0 FFI PASS)");
        } else {
            display_hal_rail_set(true);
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

        if (s_lcd_rail_gated) {
            display_hal_rail_set(true);
            s_lcd_rail_gated = false;
            s_lcd_needs_reinit = true;
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RAIL_WAIT;
        } else if (s_lcd_needs_reinit) {
            display_hal_send_swreset();
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RST_WAIT;
        } else {
            esp_err_t rerr = esp_gsp_esp_lcd_resume_paused(s_pause_token, &s_ui);
            if (rerr != ESP_OK) {
                atomic_store_explicit(&s_wake_requested, true, memory_order_release);
                return;
            }
            s_pause_token = NULL;
            ui_core_set_handle(&s_rt->core, s_ui);
            ui_core_set_sleep_blackout(&s_rt->core, false);
            s_lcd_pwr_state = LCD_PWR_ACTIVE;
            s_last_activity_us = now_us;
            s_last_ui_update_us = 0;
            ESP_LOGI(TAG, "LCD awake and active");
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_RAIL_WAIT) {
        if ((now_us - s_lcd_wake_step_us) >= LCD_WAKE_RAIL_SETTLE_US) {
            display_hal_send_swreset();
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_RST_WAIT;
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_RST_WAIT) {
        if ((now_us - s_lcd_wake_step_us) >= LCD_WAKE_SWRESET_WAIT_US) {
            display_hal_send_slpout();
            s_lcd_wake_step_us = now_us;
            s_lcd_pwr_state = LCD_PWR_WAKE_SLPOUT_WAIT;
        }
        return;
    }

    if (s_lcd_pwr_state == LCD_PWR_WAKE_SLPOUT_WAIT) {
        if ((now_us - s_lcd_wake_step_us) < LCD_WAKE_SLPOUT_WAIT_US) {
            return;
        }

        display_hal_finish_wake(s_lcd_needs_reinit);
        s_lcd_needs_reinit = false;

        esp_err_t rerr = esp_gsp_esp_lcd_resume_paused(s_pause_token, &s_ui);
        if (rerr != ESP_OK) {
            return;
        }
        s_pause_token = NULL;
        ui_core_set_handle(&s_rt->core, s_ui);
        ui_core_set_sleep_blackout(&s_rt->core, false);
        s_lcd_pwr_state = LCD_PWR_ACTIVE;
        s_last_activity_us = now_us;
        s_last_ui_update_us = 0;
        ESP_LOGI(TAG, "LCD awake and active");
    }
}

static TickType_t compute_worker_wait_ticks(int64_t now_us)
{
    if (s_lcd_pwr_state == LCD_PWR_WAKE_RAIL_WAIT) {
        int64_t rem_us = LCD_WAKE_RAIL_SETTLE_US - (now_us - s_lcd_wake_step_us);
        uint32_t ms = (rem_us > 1000LL) ? (uint32_t)((rem_us + 999LL) / 1000LL) : 1U;
        TickType_t t = pdMS_TO_TICKS(ms);
        return (t > 0) ? t : 1;
    }
    if (s_lcd_pwr_state == LCD_PWR_WAKE_RST_WAIT) {
        int64_t rem_us = LCD_WAKE_SWRESET_WAIT_US - (now_us - s_lcd_wake_step_us);
        uint32_t ms = (rem_us > 1000LL) ? (uint32_t)((rem_us + 999LL) / 1000LL) : 1U;
        TickType_t t = pdMS_TO_TICKS(ms);
        return (t > 0) ? t : 1;
    }
    if (s_lcd_pwr_state == LCD_PWR_WAKE_SLPOUT_WAIT) {
        int64_t rem_us = LCD_WAKE_SLPOUT_WAIT_US - (now_us - s_lcd_wake_step_us);
        uint32_t ms = (rem_us > 1000LL) ? (uint32_t)((rem_us + 999LL) / 1000LL) : 1U;
        TickType_t t = pdMS_TO_TICKS(ms);
        return (t > 0) ? t : 1;
    }
    return portMAX_DELAY;
}

static void hmi_worker_task(void *arg)
{
    (void)arg;
    app_telemetry_t local_tel = {0};
    uint32_t consumed_seq = 0U;
    bool have_tel = false;

    while (!atomic_load_explicit(&s_worker_stop, memory_order_acquire)) {
        bool sample_edge = false;

        portENTER_CRITICAL(&s_tel_mux);
        if (s_tel_write_seq != consumed_seq) {
            local_tel = s_latest_tel;
            consumed_seq = s_tel_write_seq;
            sample_edge = s_tel_has_sample_edge;
            s_tel_has_sample_edge = false;
            have_tel = true;
        }
        portEXIT_CRITICAL(&s_tel_mux);

        int64_t now_us = esp_timer_get_time();

        if (have_tel) {
            /* Run LCD power state machine BEFORE update_buzzer_state() so if Q2
             * (supplying both LCD_3V3 and AUDIO_3V3 on V1.0) was gated off, Q2 is
             * restored immediately before NS4150B wakes for an alarm. */
            lcd_power_service(local_tel.state, now_us);
            update_buzzer_state(local_tel.state);

            if (s_lcd_pwr_state == LCD_PWR_ACTIVE) {
                if (ui_core_take_clear_log_request(&s_rt->core)) {
                    ESP_LOGI(TAG, "Clear Log button pressed");
                    event_log_clear();
                    ui_core_set_log_entries(&s_rt->core, NULL, NULL, 0U, true);
                    s_last_log_gen = event_log_get_generation();
                    s_last_activity_us = now_us;
                }

                const uint32_t cur_log_gen = event_log_get_generation();
                const bool log_dirty = (cur_log_gen != s_last_log_gen);
                const bool state_urgent = (local_tel.state == APP_STATE_PERIPH_FAULT ||
                                           sample_edge ||
                                           log_dirty);

                if (state_urgent || ((now_us - s_last_ui_update_us) >= UI_REFRESH_INTERVAL_US)) {
                    s_last_ui_update_us = now_us;
                    ui_core_apply_telemetry(&s_rt->core, &local_tel);

                    if (log_dirty) {
                        const size_t log_count = event_log_format_newest(
                            s_rt->log_lines,
                            sizeof(s_rt->log_lines[0]),
                            s_rt->log_sevs,
                            EVENT_LOG_CAPACITY);
                        ui_core_set_log_entries(&s_rt->core,
                                                s_rt->log_lines,
                                                s_rt->log_sevs,
                                                log_count,
                                                false);
                        s_last_log_gen = cur_log_gen;
                    }
                }
            }
        }

        if (atomic_load_explicit(&s_worker_stop, memory_order_acquire)) {
            break;
        }

        TickType_t wait_ticks = compute_worker_wait_ticks(esp_timer_get_time());
        (void)ulTaskNotifyTake(pdTRUE, wait_ticks);
    }

    s_worker_task_handle = NULL;
    atomic_store_explicit(&s_worker_running, false, memory_order_release);
    vTaskDelete(NULL);
}

/* ==========================================================================
 * Public HMI Lifecycle & Telemetry Entry Points
 * ========================================================================== */

void ui_dashboard_notify_activity(void)
{
    atomic_store_explicit(&s_wake_requested, true, memory_order_release);
    wake_hmi_worker(NULL);
}

esp_err_t ui_dashboard_init(void)
{
    if (s_ui_ready) {
        return ESP_OK;
    }

    /* 1. Initialize on-demand BSP Audio Speaker Buzzer Task (I2S0 closed while idle) */
    buzzer_audio_init();

    /* 2. Initialize 1.83" 240x284 ST7789P3 SPI LCD + CST816S touch via HAL */
    esp_display_present_target_config_t display = {0};
    esp_lcd_touch_handle_t touch = NULL;
    bool shared_i2c_touch = false;

    esp_err_t err = display_hal_init(&display, &touch, &shared_i2c_touch);
    if (err != ESP_OK) {
        return err;
    }
    s_lcd_rail_gate_unsafe = shared_i2c_touch;

    /* 3. Allocate HMI runtime state in 8 MB PSRAM to keep internal SRAM free */
    s_rt = (hmi_runtime_t *)heap_caps_calloc(1, sizeof(hmi_runtime_t),
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_rt == NULL) {
        s_rt = (hmi_runtime_t *)heap_caps_calloc(1, sizeof(hmi_runtime_t), MALLOC_CAP_8BIT);
    }
    if (s_rt == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* 4. Start ESP-GSP with render task stack in PSRAM */
    esp_gsp_config_t app_cfg = ui_core_bundle_config();
    esp_gsp_esp_lcd_config_t lcd_cfg = ESP_GSP_ESP_LCD_CONFIG_INIT();
    lcd_cfg.display = display;
    lcd_cfg.touch = touch;
    lcd_cfg.touch_input_mode = ESP_GSP_TOUCH_INPUT_POLLING;
    lcd_cfg.task_priority = GSP_RENDER_TASK_PRIO;
    lcd_cfg.task_stack_psram = true;

    s_prepare_err = ESP_GSP_OK;
    err = esp_gsp_esp_lcd_start_prepared(&app_cfg, &lcd_cfg, ui_prepare_cb, NULL, &s_ui);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_gsp_esp_lcd_start_prepared failed: %s", esp_err_to_name(err));
        heap_caps_free(s_rt);
        s_rt = NULL;
        return err;
    }
    if (s_prepare_err != ESP_GSP_OK) {
        ESP_LOGW(TAG, "ui_core_init reported status 0x%x", (unsigned)s_prepare_err);
    }

    s_last_activity_us = esp_timer_get_time();
    s_last_ui_update_us = 0;
    s_lcd_pwr_state = LCD_PWR_ACTIVE;
    atomic_store_explicit(&s_worker_stop, false, memory_order_relaxed);

    /* 5. Spawn low-priority QM HMI worker (priority 3, PSRAM stack) */
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        hmi_worker_task,
        "hmi_worker",
        HMI_WORKER_TASK_STACK,
        NULL,
        HMI_WORKER_TASK_PRIO,
        &s_worker_task_handle,
        0,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
        ok = xTaskCreate(
            hmi_worker_task,
            "hmi_worker",
            HMI_WORKER_TASK_STACK,
            NULL,
            HMI_WORKER_TASK_PRIO,
            &s_worker_task_handle);
    }
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to spawn hmi_worker task");
        (void)esp_gsp_stop(s_ui);
        s_ui = NULL;
        heap_caps_free(s_rt);
        s_rt = NULL;
        return ESP_ERR_NO_MEM;
    }
    atomic_store_explicit(&s_worker_running, true, memory_order_release);

    s_ui_ready = true;
    ESP_LOGI(TAG, "1.83\" ST7789P3 LCD 3-screen ESP-GSP PageFlow initialized (%dx%d)",
             BSP_LCD_H_RES, BSP_LCD_V_RES);
    return ESP_OK;
}

void ui_dashboard_update(const app_telemetry_t *tel)
{
    if (!s_ui_ready || tel == NULL) {
        return;
    }

    portENTER_CRITICAL(&s_tel_mux);
    s_latest_tel = *tel;
    if (tel->sensor.sample_updated) {
        s_tel_has_sample_edge = true;
    }
    s_tel_write_seq++;
    portEXIT_CRITICAL(&s_tel_mux);

    wake_hmi_worker(NULL);
}

esp_err_t ui_dashboard_stop(void)
{
    if (!s_ui_ready) {
        return ESP_OK;
    }
    s_ui_ready = false;

    /* 1. Stop external HMI producer task first (Contract 3) */
    if (atomic_load_explicit(&s_worker_running, memory_order_acquire)) {
        atomic_store_explicit(&s_worker_stop, true, memory_order_release);
        wake_hmi_worker(NULL);
        for (int i = 0; i < 100 && atomic_load_explicit(&s_worker_running, memory_order_acquire); ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    /* 2. Resume if paused so stop can synchronize cleanly */
    if (s_pause_token != NULL) {
        if (s_lcd_rail_gated) {
            display_hal_rail_set(true);
            vTaskDelay(pdMS_TO_TICKS(25));
            display_hal_send_swreset();
            vTaskDelay(pdMS_TO_TICKS(25));
            display_hal_send_slpout();
            vTaskDelay(pdMS_TO_TICKS(125));
            display_hal_finish_wake(true);
            s_lcd_rail_gated = false;
            s_lcd_needs_reinit = false;
        }
        (void)esp_gsp_esp_lcd_resume_paused(s_pause_token, &s_ui);
        s_pause_token = NULL;
    }

    /* 3. Quiesce QR Canvas & callbacks, synchronize via esp_gsp_flush(), then esp_gsp_stop() */
    if (s_rt != NULL && s_ui != NULL) {
        ui_core_set_handle(&s_rt->core, s_ui);
        ui_core_quiesce_for_stop(&s_rt->core);
        (void)esp_gsp_flush(s_ui, 250U);
    }

    if (s_ui != NULL) {
        esp_gsp_err_t stop_err = ESP_GSP_ERR_TIMEOUT;
        for (int attempt = 0; attempt < 10; ++attempt) {
            stop_err = esp_gsp_stop(s_ui);
            if (stop_err != ESP_GSP_ERR_TIMEOUT) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(25));
        }
        if (stop_err != ESP_GSP_OK) {
            ESP_LOGE(TAG, "esp_gsp_stop failed: 0x%x", (unsigned)stop_err);
            return ESP_FAIL;
        }
        s_ui = NULL;
    }

    if (s_rt != NULL) {
        heap_caps_free(s_rt);
        s_rt = NULL;
    }
    return ESP_OK;
}
