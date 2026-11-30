/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * System Event Log (QM Non-Interfering Observer)
 *
 * Maintains a fixed 32-entry static RAM ring of timestamped system events
 * (boots, reboots, CO2 warnings/alarms/clears/acknowledgements, peripheral
 * faults, threshold parameter updates, and LP/HP self-test failures) for HMI
 * Screen 3. Snapshots the ring asynchronously to NVS from a priority-2
 * background task while healthy, never touching flash on the safety loop or
 * during peripheral fault / hang injection states.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "app_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Fixed number of event records kept in the static RAM ring and NVS blob */
#define EVENT_LOG_CAPACITY  32U

/**
 * @brief Visual severity level used by the HMI log screen to pick text colors.
 */
typedef enum {
    EVENT_LOG_SEV_MUTED = 0,  /**< Normal lifecycle events (boot, clear, ack) */
    EVENT_LOG_SEV_WARN,       /**< Warnings, parameter edits, software/reset reboots */
    EVENT_LOG_SEV_ALARM,      /**< Alarms, peripheral faults, BIST/audit fails, crash resets */
} event_log_severity_t;

/**
 * @brief Reboot causes recorded before intentional system/network resets.
 */
typedef enum {
    EVENT_REBOOT_WIFI_RESET = 0,
    EVENT_REBOOT_FACTORY_RESET,
} event_reboot_reason_t;

/**
 * @brief Initialize the static event log ring, restore any prior NVS snapshot
 *        ("co2log" / "elog"), append the current boot's esp_reset_reason(), and
 *        start the priority-2 debounced NVS persistence task.
 *
 * @param nvs_ready true if NVS flash was initialized successfully
 * @return ESP_OK on success
 */
esp_err_t event_log_init(bool nvs_ready);

/**
 * @brief Observe the latest telemetry snapshot and append records on state,
 *        latch, fault, threshold, or failed-test edges.
 *
 * Non-blocking and heap-free: updates only the static RAM ring and notifies the
 * background NVS task when the system is healthy.
 *
 * @param tel Latest application telemetry snapshot
 */
void event_log_observe(const app_telemetry_t *tel);

/**
 * @brief Record an impending reboot requested by the IIoT / provisioning stack.
 *
 * @param reason Wi-Fi reset or factory reset reason
 */
void event_log_record_reboot(event_reboot_reason_t reason);

/**
 * @brief Mark the start of boot-time NVS parameter restoration so restored
 *        thresholds seed the observer baseline instead of logging a PARAM edit.
 */
void event_log_begin_param_restore(void);

/**
 * @brief Complete boot-time NVS parameter restoration and synchronize the
 *        active warning/alarm thresholds into the observer baseline.
 *
 * @param warn_ppm  Active warning threshold in ppm
 * @param alarm_ppm Active alarm threshold in ppm
 */
void event_log_end_param_restore(uint16_t warn_ppm, uint16_t alarm_ppm);

/**
 * @brief Clear all stored event log records in static RAM and schedule a
 *        background NVS update (safe to invoke from an LVGL UI touch callback).
 */
void event_log_clear(void);

/**
 * @brief Return the monotonic ring generation counter so the HMI only formats
 *        and updates LVGL labels when at least one new record arrived.
 */
uint32_t event_log_get_generation(void);

/**
 * @brief Format all ring entries newest-first for HMI rendering.
 *
 * Copies a consistent snapshot of the ring under a short critical section, then
 * formats up to @p max_entries lines outside the lock.
 *
 * @param lines        Output array of character buffers
 * @param line_buf_sz  Byte capacity of each line buffer in @p lines
 * @param severities   Optional output array receiving each line's severity
 * @param max_entries  Maximum number of lines to populate (e.g. EVENT_LOG_CAPACITY)
 * @return Number of valid formatted entries (0 .. max_entries)
 */
size_t event_log_format_newest(char lines[][40],
                               size_t line_buf_sz,
                               event_log_severity_t *severities,
                               size_t max_entries);

#ifdef __cplusplus
}
#endif
