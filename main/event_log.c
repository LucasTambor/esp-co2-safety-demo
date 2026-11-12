/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "event_log.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "event_log";

/* NVS storage identifiers */
#define EVENT_LOG_NVS_NS            "co2log"
#define EVENT_LOG_NVS_KEY           "elog"
#define EVENT_LOG_BLOB_MAGIC        0x454C4F47UL /* "ELOG" */
#define EVENT_LOG_BLOB_VERSION      1U

/* Unix timestamp for 2024-01-01 00:00:00 UTC.
 * Values >= this threshold are wall-clock Unix timestamps (formatted HH:MM:SS);
 * values below it are monotonic uptimes in seconds (formatted +HH:MM:SS). */
#define EVENT_LOG_UNIX_2024_SEC     1704067200UL

/* Background NVS snapshot task configuration (strictly QM priority 2) */
#define EVENT_LOG_NVS_TASK_PRIO     2U
#define EVENT_LOG_NVS_TASK_STACK    3072U
#define EVENT_LOG_SETTLE_DELAY_MS   1200U
#define EVENT_LOG_MIN_COMMIT_GAP_MS 3000U

typedef enum {
    EVT_KIND_BOOT = 1,
    EVT_KIND_REBOOT,
    EVT_KIND_WARN,
    EVT_KIND_ALARM,
    EVT_KIND_CLEAR,
    EVT_KIND_ACK,
    EVT_KIND_FAULT,
    EVT_KIND_PARAM,
    EVT_KIND_TEST_FAIL,
} event_kind_t;

typedef enum {
    TEST_ID_LP_PB_CPU = 0,
    TEST_ID_LP_PB_CSR,
    TEST_ID_LP_PB_MARCH,
    TEST_ID_LP_PB_ABR,
    TEST_ID_LP_PB_CRC,
    TEST_ID_LP_RT_REG,
    TEST_ID_LP_RT_CSR,
    TEST_ID_LP_RT_MAR,
    TEST_ID_LP_RT_ABR,
    TEST_ID_LP_RT_STK,
    TEST_ID_HP_CPU,
    TEST_ID_HP_CSR,
    TEST_ID_HP_RAM,
    TEST_ID_COUNT
} event_test_id_t;

/* Marks a record whose ts_sec holds monotonic uptime seconds from the current
 * boot so it can be converted to a wall-clock Unix timestamp once SNTP syncs. */
#define EVT_REC_FLAG_CUR_BOOT_UPTIME 0x0001U

/**
 * @brief Compact 12-byte event record stored in static RAM and NVS.
 */
typedef struct {
    uint8_t  kind;      /**< event_kind_t */
    uint8_t  code;      /**< Reset reason, reboot reason, or event_test_id_t */
    uint16_t val0;      /**< Primary value (eCO2 ppm, warn ppm, or fault mask) */
    uint16_t val1;      /**< Secondary value (alarm ppm or link state) */
    uint16_t flags;     /**< Record flags (e.g. EVT_REC_FLAG_CUR_BOOT_UPTIME) */
    uint32_t ts_sec;    /**< Unix epoch seconds (>= 2024) or uptime seconds */
} event_record_t;

typedef struct {
    uint32_t       magic;
    uint16_t       version;
    uint8_t        head;   /**< Next write slot (0 .. EVENT_LOG_CAPACITY - 1) */
    uint8_t        count;  /**< Valid entries (0 .. EVENT_LOG_CAPACITY) */
    event_record_t records[EVENT_LOG_CAPACITY];
    uint32_t       crc32;
} event_log_blob_t;

typedef struct {
    bool        initialized;
    app_state_t prev_state;
    bool        prev_latch_waiting;
    uint32_t    prev_fault_mask;
    uint16_t    warn_ppm;
    uint16_t    alarm_ppm;
    uint8_t     prev_pb_fail_mask;
    uint8_t     prev_rt_fail_mask;
    uint8_t     prev_hp_fail_mask;
} event_observer_state_t;

static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
static event_record_t s_ring[EVENT_LOG_CAPACITY];
static uint8_t s_head = 0U;
static uint8_t s_count = 0U;
static volatile uint32_t s_generation = 1U;
static volatile uint32_t s_nvs_saved_gen = 1U;
static volatile bool s_fault_inhibit = false;
static bool s_param_restoring = false;
static bool s_wall_clock_backfilled = false;
static uint32_t s_last_tz_crc = 0U;
static bool s_log_initialized = false;
static bool s_nvs_enabled = false;

static event_observer_state_t s_obs;

static StaticTask_t s_nvs_task_tcb;
static StackType_t  s_nvs_task_stack[EVENT_LOG_NVS_TASK_STACK / sizeof(StackType_t)];
static TaskHandle_t s_nvs_task_handle = NULL;

static uint32_t capture_timestamp_sec(uint16_t *out_flags)
{
    time_t now = 0;
    (void)time(&now);
    if (now >= (time_t)EVENT_LOG_UNIX_2024_SEC) {
        *out_flags = 0U;
        return (uint32_t)now;
    }
    int64_t up_us = esp_timer_get_time();
    if (up_us < 0) {
        up_us = 0;
    }
    uint32_t up_sec = (uint32_t)(up_us / 1000000LL);
    if (up_sec >= EVENT_LOG_UNIX_2024_SEC) {
        up_sec = EVENT_LOG_UNIX_2024_SEC - 1UL;
    }
    *out_flags = EVT_REC_FLAG_CUR_BOOT_UPTIME;
    return up_sec;
}

static uint32_t compute_blob_crc(const event_log_blob_t *blob)
{
    return esp_rom_crc32_le(0U,
                            (const uint8_t *)blob,
                            offsetof(event_log_blob_t, crc32));
}

static void ring_push(uint8_t kind, uint8_t code, uint16_t val0, uint16_t val1, bool allow_nvs_wake)
{
    uint16_t rec_flags = 0U;
    uint32_t ts_sec = capture_timestamp_sec(&rec_flags);

    event_record_t rec = {
        .kind   = kind,
        .code   = code,
        .val0   = val0,
        .val1   = val1,
        .flags  = rec_flags,
        .ts_sec = ts_sec,
    };

    portENTER_CRITICAL(&s_ring_mux);
    s_ring[s_head] = rec;
    s_head = (uint8_t)((s_head + 1U) % EVENT_LOG_CAPACITY);
    if (s_count < EVENT_LOG_CAPACITY) {
        s_count++;
    }
    s_generation++;
    portEXIT_CRITICAL(&s_ring_mux);

    if (allow_nvs_wake && !s_fault_inhibit && s_nvs_task_handle != NULL) {
        xTaskNotifyGive(s_nvs_task_handle);
    }
}

static void load_ring_from_nvs(void)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(EVENT_LOG_NVS_NS, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return;
    }

    event_log_blob_t blob;
    size_t len = sizeof(blob);
    err = nvs_get_blob(handle, EVENT_LOG_NVS_KEY, &blob, &len);
    nvs_close(handle);

    if (err != ESP_OK || len != sizeof(blob)) {
        return;
    }

    if (blob.magic != EVENT_LOG_BLOB_MAGIC ||
        blob.version != EVENT_LOG_BLOB_VERSION ||
        blob.head >= EVENT_LOG_CAPACITY ||
        blob.count > EVENT_LOG_CAPACITY ||
        compute_blob_crc(&blob) != blob.crc32) {
        ESP_LOGW(TAG, "Ignoring invalid NVS event log blob");
        return;
    }

    portENTER_CRITICAL(&s_ring_mux);
    memcpy(s_ring, blob.records, sizeof(s_ring));
    /* Clear current-boot uptime flags on records originating from prior boots */
    for (size_t i = 0U; i < EVENT_LOG_CAPACITY; i++) {
        s_ring[i].flags &= (uint16_t)~EVT_REC_FLAG_CUR_BOOT_UPTIME;
    }
    s_head  = blob.head;
    s_count = blob.count;
    s_generation++;
    s_nvs_saved_gen = s_generation;
    portEXIT_CRITICAL(&s_ring_mux);

    ESP_LOGI(TAG, "Restored %u event log record(s) from NVS", (unsigned)blob.count);
}

static void event_log_nvs_task(void *arg)
{
    (void)arg;
    int64_t last_commit_us = 0;

    while (1) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* Settle window ensures a developing peripheral fault or checkpoint
         * starvation resets via LP WDT without starting flash/NVS writes. */
        vTaskDelay(pdMS_TO_TICKS(EVENT_LOG_SETTLE_DELAY_MS));

        int64_t now_us = esp_timer_get_time();
        if (last_commit_us > 0) {
            int64_t elapsed_ms = (now_us - last_commit_us) / 1000LL;
            if (elapsed_ms < (int64_t)EVENT_LOG_MIN_COMMIT_GAP_MS) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((int64_t)EVENT_LOG_MIN_COMMIT_GAP_MS - elapsed_ms)));
            }
        }

        if (s_fault_inhibit || !s_nvs_enabled) {
            continue;
        }

        event_log_blob_t snapshot;
        uint32_t snap_gen = 0U;

        portENTER_CRITICAL(&s_ring_mux);
        snap_gen         = s_generation;
        snapshot.magic   = EVENT_LOG_BLOB_MAGIC;
        snapshot.version = EVENT_LOG_BLOB_VERSION;
        snapshot.head    = s_head;
        snapshot.count   = s_count;
        memcpy(snapshot.records, s_ring, sizeof(snapshot.records));
        portEXIT_CRITICAL(&s_ring_mux);

        if (snap_gen == s_nvs_saved_gen || s_fault_inhibit) {
            continue;
        }

        snapshot.crc32 = compute_blob_crc(&snapshot);

        nvs_handle_t handle = 0;
        if (nvs_open(EVENT_LOG_NVS_NS, NVS_READWRITE, &handle) == ESP_OK) {
            if (!s_fault_inhibit) {
                esp_err_t err = nvs_set_blob(handle, EVENT_LOG_NVS_KEY, &snapshot, sizeof(snapshot));
                if (err == ESP_OK && !s_fault_inhibit) {
                    err = nvs_commit(handle);
                }
                if (err == ESP_OK) {
                    s_nvs_saved_gen = snap_gen;
                    last_commit_us = esp_timer_get_time();
                } else {
                    ESP_LOGW(TAG, "NVS commit skipped/failed: %s", esp_err_to_name(err));
                }
            }
            nvs_close(handle);
        }
    }
}

esp_err_t event_log_init(bool nvs_ready)
{
    if (s_log_initialized) {
        return ESP_OK;
    }

    memset(&s_obs, 0, sizeof(s_obs));
    s_nvs_enabled = nvs_ready;

    if (s_nvs_enabled) {
        load_ring_from_nvs();
    }

    esp_reset_reason_t rst = esp_reset_reason();
    ring_push(EVT_KIND_BOOT, (uint8_t)rst, 0U, 0U, false);

    if (s_nvs_enabled) {
        s_nvs_task_handle = xTaskCreateStatic(event_log_nvs_task,
                                              "elog_nvs",
                                              EVENT_LOG_NVS_TASK_STACK / sizeof(StackType_t),
                                              NULL,
                                              EVENT_LOG_NVS_TASK_PRIO,
                                              s_nvs_task_stack,
                                              &s_nvs_task_tcb);
        if (s_nvs_task_handle != NULL) {
            xTaskNotifyGive(s_nvs_task_handle);
        } else {
            ESP_LOGW(TAG, "Failed to start static elog_nvs task");
        }
    }

    s_log_initialized = true;
    return ESP_OK;
}

static void observe_failed_tests(const app_telemetry_t *tel)
{
    if (tel->lp_bist.postboot_received) {
        uint8_t pb_fail = 0U;
        if (!tel->lp_bist.pb_cpu_reg)     { pb_fail |= (1U << 0); }
        if (!tel->lp_bist.pb_cpu_csr)     { pb_fail |= (1U << 1); }
        if (!tel->lp_bist.pb_ram_march_x) { pb_fail |= (1U << 2); }
        if (!tel->lp_bist.pb_ram_abraham) { pb_fail |= (1U << 3); }
        if (!tel->lp_bist.pb_flash_crc)   { pb_fail |= (1U << 4); }

        uint8_t pb_rising = (uint8_t)(pb_fail & (uint8_t)~s_obs.prev_pb_fail_mask);
        for (uint8_t bit = 0U; bit < 5U; bit++) {
            if ((pb_rising & (1U << bit)) != 0U) {
                ring_push(EVT_KIND_TEST_FAIL, (uint8_t)(TEST_ID_LP_PB_CPU + bit), 0U, 0U, true);
            }
        }
        s_obs.prev_pb_fail_mask = pb_fail;
    }

    if (tel->lp_rx_count > 0U) {
        uint8_t rt_fail = 0U;
        if (!tel->lp_bist.rt_cpu_reg)      { rt_fail |= (1U << 0); }
        if (!tel->lp_bist.rt_cpu_csr)      { rt_fail |= (1U << 1); }
        if (!tel->lp_bist.rt_ram_march_a)  { rt_fail |= (1U << 2); }
        if (!tel->lp_bist.rt_ram_abraham)  { rt_fail |= (1U << 3); }
        if (!tel->lp_bist.rt_stack_canary) { rt_fail |= (1U << 4); }

        uint8_t rt_rising = (uint8_t)(rt_fail & (uint8_t)~s_obs.prev_rt_fail_mask);
        for (uint8_t bit = 0U; bit < 5U; bit++) {
            if ((rt_rising & (1U << bit)) != 0U) {
                ring_push(EVT_KIND_TEST_FAIL, (uint8_t)(TEST_ID_LP_RT_REG + bit), 0U, 0U, true);
            }
        }
        s_obs.prev_rt_fail_mask = rt_fail;
    }

    uint8_t hp_fail = 0U;
    if (tel->hp_audit.cpu_valid && !tel->hp_audit.cpu_pass) { hp_fail |= (1U << 0); }
    if (tel->hp_audit.csr_valid && !tel->hp_audit.csr_pass) { hp_fail |= (1U << 1); }
    if (tel->hp_audit.ram_valid && !tel->hp_audit.ram_pass) { hp_fail |= (1U << 2); }

    uint8_t hp_rising = (uint8_t)(hp_fail & (uint8_t)~s_obs.prev_hp_fail_mask);
    for (uint8_t bit = 0U; bit < 3U; bit++) {
        if ((hp_rising & (1U << bit)) != 0U) {
            ring_push(EVT_KIND_TEST_FAIL, (uint8_t)(TEST_ID_HP_CPU + bit), 0U, 0U, true);
        }
    }
    s_obs.prev_hp_fail_mask = hp_fail;
}

static void sync_wall_clock_and_tz(bool allow_nvs_wake)
{
    /* Re-render wall-clock labels if RainMaker applies or updates TZ */
    const char *tz = getenv("TZ");
    uint32_t tz_crc = (tz != NULL) ? esp_rom_crc32_le(0U, (const uint8_t *)tz, strlen(tz)) : 0U;
    if (tz_crc != s_last_tz_crc) {
        s_last_tz_crc = tz_crc;
        portENTER_CRITICAL(&s_ring_mux);
        s_generation++;
        portEXIT_CRITICAL(&s_ring_mux);
    }

    if (s_wall_clock_backfilled) {
        return;
    }

    time_t now = 0;
    (void)time(&now);
    if (now < (time_t)EVENT_LOG_UNIX_2024_SEC) {
        return;
    }

    int64_t up_us = esp_timer_get_time();
    uint32_t cur_up_sec = (up_us > 0) ? (uint32_t)(up_us / 1000000LL) : 0U;
    uint32_t now_u32 = (uint32_t)now;
    uint32_t boot_epoch = ((uint64_t)now_u32 >= (uint64_t)EVENT_LOG_UNIX_2024_SEC + (uint64_t)cur_up_sec)
                          ? (now_u32 - cur_up_sec)
                          : (uint32_t)EVENT_LOG_UNIX_2024_SEC;

    bool updated_any = false;
    portENTER_CRITICAL(&s_ring_mux);
    for (uint8_t i = 0U; i < s_count; i++) {
        uint8_t idx = (uint8_t)((s_head + EVENT_LOG_CAPACITY - s_count + i) % EVENT_LOG_CAPACITY);
        if ((s_ring[idx].flags & EVT_REC_FLAG_CUR_BOOT_UPTIME) != 0U &&
            s_ring[idx].ts_sec < EVENT_LOG_UNIX_2024_SEC) {
            s_ring[idx].ts_sec = boot_epoch + s_ring[idx].ts_sec;
            s_ring[idx].flags &= (uint16_t)~EVT_REC_FLAG_CUR_BOOT_UPTIME;
            updated_any = true;
        }
    }
    if (updated_any) {
        s_generation++;
    }
    s_wall_clock_backfilled = true;
    portEXIT_CRITICAL(&s_ring_mux);

    if (updated_any) {
        ESP_LOGI(TAG, "Backfilled current-boot event timestamps with SNTP wall-clock time");
        if (allow_nvs_wake && !s_fault_inhibit && s_nvs_task_handle != NULL) {
            xTaskNotifyGive(s_nvs_task_handle);
        }
    }
}

void event_log_observe(const app_telemetry_t *tel)
{
    if (!s_log_initialized || tel == NULL) {
        return;
    }

    bool fault_now = (tel->state == APP_STATE_PERIPH_FAULT) ||
                     tel->fault_injection_active ||
                     (tel->app_fault_mask != APP_FAULT_NONE);
    s_fault_inhibit = fault_now;

    sync_wall_clock_and_tz(!fault_now);

    observe_failed_tests(tel);

    if (!s_obs.initialized) {
        s_obs.initialized        = true;
        s_obs.prev_state         = tel->state;
        s_obs.prev_latch_waiting = tel->alarm_manual_latch_waiting;
        s_obs.prev_fault_mask    = tel->app_fault_mask;

        portENTER_CRITICAL(&s_ring_mux);
        s_obs.warn_ppm  = tel->warning_threshold_ppm;
        s_obs.alarm_ppm = tel->alarm_threshold_ppm;
        portEXIT_CRITICAL(&s_ring_mux);

        if (tel->state == APP_STATE_WARNING) {
            ring_push(EVT_KIND_WARN, 0U, tel->sensor.eco2_ppm, 0U, true);
        } else if (tel->state == APP_STATE_CO2_ALARM) {
            ring_push(EVT_KIND_ALARM, 0U, tel->sensor.eco2_ppm, 0U, true);
        } else if (tel->state == APP_STATE_PERIPH_FAULT || tel->app_fault_mask != APP_FAULT_NONE) {
            ring_push(EVT_KIND_FAULT, 0U,
                      (uint16_t)tel->app_fault_mask,
                      (uint16_t)tel->lp_link_state,
                      false);
        }
        return;
    }

    /* 1. Threshold parameter updates (ignore boot-time NVS restoration) */
    bool log_param_change = false;
    portENTER_CRITICAL(&s_ring_mux);
    if (s_param_restoring) {
        s_obs.warn_ppm  = tel->warning_threshold_ppm;
        s_obs.alarm_ppm = tel->alarm_threshold_ppm;
    } else if (tel->warning_threshold_ppm != s_obs.warn_ppm ||
               tel->alarm_threshold_ppm   != s_obs.alarm_ppm) {
        s_obs.warn_ppm  = tel->warning_threshold_ppm;
        s_obs.alarm_ppm = tel->alarm_threshold_ppm;
        log_param_change = true;
    }
    portEXIT_CRITICAL(&s_ring_mux);

    if (log_param_change) {
        ring_push(EVT_KIND_PARAM, 0U,
                  tel->warning_threshold_ppm,
                  tel->alarm_threshold_ppm,
                  !fault_now);
    }

    /* 2. Manual alarm latch release (operator acknowledgement) */
    if (s_obs.prev_state == APP_STATE_CO2_ALARM &&
        s_obs.prev_latch_waiting &&
        !tel->alarm_manual_latch_waiting &&
        (tel->state == APP_STATE_NORMAL || tel->state == APP_STATE_WARNING)) {
        ring_push(EVT_KIND_ACK, 0U, tel->sensor.eco2_ppm, 0U, !fault_now);
    }

    /* 3. Process state & fault edges */
    uint32_t new_fault_bits = tel->app_fault_mask & ~s_obs.prev_fault_mask;

    if (tel->state != s_obs.prev_state) {
        switch (tel->state) {
        case APP_STATE_WARNING:
            ring_push(EVT_KIND_WARN, 0U, tel->sensor.eco2_ppm, 0U, !fault_now);
            break;
        case APP_STATE_CO2_ALARM:
            ring_push(EVT_KIND_ALARM, 0U, tel->sensor.eco2_ppm, 0U, !fault_now);
            break;
        case APP_STATE_NORMAL:
            if (s_obs.prev_state == APP_STATE_WARNING ||
                s_obs.prev_state == APP_STATE_CO2_ALARM) {
                ring_push(EVT_KIND_CLEAR, 0U, tel->sensor.eco2_ppm, 0U, !fault_now);
            }
            break;
        case APP_STATE_PERIPH_FAULT:
            ring_push(EVT_KIND_FAULT, 0U,
                      (uint16_t)tel->app_fault_mask,
                      (uint16_t)tel->lp_link_state,
                      false);
            new_fault_bits = 0U;
            break;
        case APP_STATE_INIT:
        default:
            break;
        }
    }

    if (new_fault_bits != 0U) {
        ring_push(EVT_KIND_FAULT, 0U,
                  (uint16_t)tel->app_fault_mask,
                  (uint16_t)tel->lp_link_state,
                  false);
    }

    s_obs.prev_state         = tel->state;
    s_obs.prev_latch_waiting = tel->alarm_manual_latch_waiting;
    s_obs.prev_fault_mask    = tel->app_fault_mask;
}

void event_log_record_reboot(event_reboot_reason_t reason)
{
    if (!s_log_initialized) {
        return;
    }
    bool allow_nvs = (reason != EVENT_REBOOT_FACTORY_RESET);
    ring_push(EVT_KIND_REBOOT, (uint8_t)reason, 0U, 0U, allow_nvs);
}

void event_log_begin_param_restore(void)
{
    portENTER_CRITICAL(&s_ring_mux);
    s_param_restoring = true;
    portEXIT_CRITICAL(&s_ring_mux);
}

void event_log_end_param_restore(uint16_t warn_ppm, uint16_t alarm_ppm)
{
    portENTER_CRITICAL(&s_ring_mux);
    if (warn_ppm != 0U) {
        s_obs.warn_ppm = warn_ppm;
    }
    if (alarm_ppm != 0U) {
        s_obs.alarm_ppm = alarm_ppm;
    }
    s_param_restoring = false;
    portEXIT_CRITICAL(&s_ring_mux);
}

void event_log_clear(void)
{
    if (!s_log_initialized) {
        return;
    }

    portENTER_CRITICAL(&s_ring_mux);
    memset(s_ring, 0, sizeof(s_ring));
    s_head  = 0U;
    s_count = 0U;
    s_generation++;
    portEXIT_CRITICAL(&s_ring_mux);

    ESP_LOGI(TAG, "Event log cleared by operator");
    if (!s_fault_inhibit && s_nvs_task_handle != NULL) {
        xTaskNotifyGive(s_nvs_task_handle);
    }
}

uint32_t event_log_get_generation(void)
{
    return s_generation;
}

static const char *reset_reason_short_str(esp_reset_reason_t rst, event_log_severity_t *out_sev)
{
    switch (rst) {
    case ESP_RST_POWERON:
        *out_sev = EVENT_LOG_SEV_MUTED;
        return "POWERON";
    case ESP_RST_SW:
        *out_sev = EVENT_LOG_SEV_WARN;
        return "SW";
    case ESP_RST_WDT:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "RTCWDT";
    case ESP_RST_PANIC:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "PANIC";
    case ESP_RST_BROWNOUT:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "BROWNOUT";
    case ESP_RST_INT_WDT:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "INTWDT";
    case ESP_RST_TASK_WDT:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "TASKWDT";
    case ESP_RST_DEEPSLEEP:
        *out_sev = EVENT_LOG_SEV_MUTED;
        return "DEEPSLP";
    case ESP_RST_USB:
        *out_sev = EVENT_LOG_SEV_MUTED;
        return "USB";
    case ESP_RST_JTAG:
        *out_sev = EVENT_LOG_SEV_MUTED;
        return "JTAG";
    case ESP_RST_PWR_GLITCH:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "GLITCH";
    case ESP_RST_CPU_LOCKUP:
        *out_sev = EVENT_LOG_SEV_ALARM;
        return "LOCKUP";
    default:
        *out_sev = EVENT_LOG_SEV_WARN;
        return "OTHER";
    }
}

static const char *test_id_short_str(uint8_t code)
{
    static const char *const names[TEST_ID_COUNT] = {
        [TEST_ID_LP_PB_CPU]   = "LP-PB CPU",
        [TEST_ID_LP_PB_CSR]   = "LP-PB CSR",
        [TEST_ID_LP_PB_MARCH] = "LP-PB MARCH",
        [TEST_ID_LP_PB_ABR]   = "LP-PB ABR",
        [TEST_ID_LP_PB_CRC]   = "LP-PB CRC",
        [TEST_ID_LP_RT_REG]   = "LP-RT REG",
        [TEST_ID_LP_RT_CSR]   = "LP-RT CSR",
        [TEST_ID_LP_RT_MAR]   = "LP-RT MAR",
        [TEST_ID_LP_RT_ABR]   = "LP-RT ABR",
        [TEST_ID_LP_RT_STK]   = "LP-RT STK",
        [TEST_ID_HP_CPU]      = "HP CPU",
        [TEST_ID_HP_CSR]      = "HP CSR",
        [TEST_ID_HP_RAM]      = "HP RAM",
    };
    if (code < (uint8_t)TEST_ID_COUNT) {
        return names[code];
    }
    return "BIST";
}

static void format_timestamp(uint32_t ts_sec, char *buf, size_t buf_sz)
{
    if (ts_sec >= EVENT_LOG_UNIX_2024_SEC) {
        time_t t = (time_t)ts_sec;
        struct tm tm_info;
        if (localtime_r(&t, &tm_info) != NULL) {
            snprintf(buf, buf_sz, "%02d:%02d:%02d",
                     tm_info.tm_hour, tm_info.tm_min, tm_info.tm_sec);
            return;
        }
    }

    uint32_t hh = (ts_sec / 3600UL) % 100UL;
    uint32_t mm = (ts_sec / 60UL) % 60UL;
    uint32_t ss = ts_sec % 60UL;
    snprintf(buf, buf_sz, "+%02" PRIu32 ":%02" PRIu32 ":%02" PRIu32, hh, mm, ss);
}

static event_log_severity_t format_single_record(const event_record_t *rec,
                                                 char *out_buf,
                                                 size_t out_sz)
{
    char ts[16];
    format_timestamp(rec->ts_sec, ts, sizeof(ts));

    event_log_severity_t sev = EVENT_LOG_SEV_MUTED;

    switch ((event_kind_t)rec->kind) {
    case EVT_KIND_BOOT: {
        const char *rst_str = reset_reason_short_str((esp_reset_reason_t)rec->code, &sev);
        snprintf(out_buf, out_sz, "%s BOOT %s", ts, rst_str);
        break;
    }
    case EVT_KIND_REBOOT:
        sev = EVENT_LOG_SEV_WARN;
        snprintf(out_buf, out_sz, "%s REBOOT %s",
                 ts,
                 (rec->code == (uint8_t)EVENT_REBOOT_FACTORY_RESET) ? "FACT RST" : "WIFI RST");
        break;
    case EVT_KIND_WARN:
        sev = EVENT_LOG_SEV_WARN;
        snprintf(out_buf, out_sz, "%s WARN %u ppm", ts, (unsigned)rec->val0);
        break;
    case EVT_KIND_ALARM:
        sev = EVENT_LOG_SEV_ALARM;
        snprintf(out_buf, out_sz, "%s ALARM %u ppm", ts, (unsigned)rec->val0);
        break;
    case EVT_KIND_CLEAR:
        sev = EVENT_LOG_SEV_MUTED;
        snprintf(out_buf, out_sz, "%s CLEAR %u ppm", ts, (unsigned)rec->val0);
        break;
    case EVT_KIND_ACK:
        sev = EVENT_LOG_SEV_MUTED;
        snprintf(out_buf, out_sz, "%s ACK %u ppm", ts, (unsigned)rec->val0);
        break;
    case EVT_KIND_FAULT: {
        sev = EVENT_LOG_SEV_ALARM;
        uint16_t mask = rec->val0;
        const char *tag = "INIT";
        if (mask == APP_FAULT_RELAY_READBACK) {
            tag = "IO4";
        } else if (mask == APP_FAULT_SENSOR_PLAUS) {
            tag = "SENS";
        } else if (mask == APP_FAULT_INJECTED_HANG) {
            tag = "HANG";
        } else if (mask == APP_FAULT_DATA_CORRUPTION) {
            tag = "SHADOW";
        } else if (mask != 0U) {
            tag = "MULTI";
        }
        snprintf(out_buf, out_sz, "%s FAULT %s 0x%02X", ts, tag, (unsigned)mask);
        break;
    }
    case EVT_KIND_PARAM:
        sev = EVENT_LOG_SEV_WARN;
        snprintf(out_buf, out_sz, "%s PARAM W:%u A:%u",
                 ts, (unsigned)rec->val0, (unsigned)rec->val1);
        break;
    case EVT_KIND_TEST_FAIL:
        sev = EVENT_LOG_SEV_ALARM;
        snprintf(out_buf, out_sz, "%s FAIL %s", ts, test_id_short_str(rec->code));
        break;
    default:
        sev = EVENT_LOG_SEV_MUTED;
        snprintf(out_buf, out_sz, "%s EVT %u", ts, (unsigned)rec->kind);
        break;
    }

    return sev;
}

size_t event_log_format_newest(char lines[][40],
                               size_t line_buf_sz,
                               event_log_severity_t *severities,
                               size_t max_entries)
{
    if (lines == NULL || line_buf_sz == 0U || max_entries == 0U) {
        return 0U;
    }

    event_record_t snap[EVENT_LOG_CAPACITY];
    uint8_t head  = 0U;
    uint8_t count = 0U;

    portENTER_CRITICAL(&s_ring_mux);
    head  = s_head;
    count = s_count;
    if (count > 0U) {
        memcpy(snap, s_ring, sizeof(snap));
    }
    portEXIT_CRITICAL(&s_ring_mux);

    size_t out_n = (count < max_entries) ? (size_t)count : max_entries;
    for (size_t i = 0U; i < out_n; i++) {
        /* Walk backwards from head - 1 (newest) */
        uint8_t slot = (uint8_t)((head + EVENT_LOG_CAPACITY - 1U - (uint8_t)i) % EVENT_LOG_CAPACITY);
        event_log_severity_t sev = format_single_record(&snap[slot], lines[i], line_buf_sz);
        if (severities != NULL) {
            severities[i] = sev;
        }
    }

    return out_n;
}
