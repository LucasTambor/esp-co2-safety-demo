/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ESP-SensairShuttle Industrial HMI Dashboard (1.83" 240x284 ST7789P3 LCD
 * via ESP-GSP + On-Demand I2S0 PDM Audible Alarm Speaker).
 *
 * Horizontal 3-screen ESP-GSP PageFlow (boots on center Safety Dashboard):
 *  - Screen 1 (Center Page): Main IEC 60730 Safety Dashboard:
 *     1. Top Status Banner: Application state (NORMAL, WARNING, CO2 ALARM, PERIPH FAULT)
 *        and live LP<->HP Mailbox link heartbeat.
 *     2. Process & Actuator Panel: Live eCO2 (ppm), Warning/Alarm/Recovery setpoints,
 *        Temperature (C), Humidity (%RH), Gas Resistance (kOhm), Relay coil state
 *        (CLOSED [GPIO4=1] vs OPEN [GPIO4=0]), and GPIO4 physical pad readback status.
 *     3. LP<->HP Mailbox Communication Bar: Raw LP_STATUS hex bitmask (e.g. 40000067h),
 *        LP RX frame counter, CKPT TX counter, and Q&A / IRQ link state.
 *     4. Granular IEC 60730 BIST & Host Audit Matrix:
 *        - LP-Core BIST badges: REG, CSR, MAR, ABR, STK, CRC
 *        - HP-Core Host Audit badges: CPU, CSR, RAM
 *  - Screen 2 (Right Page, swipe left): ESP RainMaker BLE QR & Cloud Status.
 *  - Screen 3 (Left Page, swipe right): Timestamped System Event Log (boots,
 *     reboots, alarms, threshold changes, peripheral faults, and failed tests).
 */

#pragma once

#include "esp_err.h"
#include "app_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the ESP-SensairShuttle 1.83" ST7789P3 LCD (ESP-GSP),
 *        QM HMI application worker task, and on-demand I2S0 PDM buzzer task.
 *
 * Safe to call before LP Safety Companion startup so that the ~150 ms SPI LCD
 * reset/init sequence does not consume runtime checkpoint loops.
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ui_dashboard_init(void);

/**
 * @brief Publish the latest supervised application telemetry snapshot to the
 *        asynchronous QM HMI worker and audible alarm state machine.
 *
 * Wait-free (<5 us spinlock copy + task notification): never blocks the
 * supervised application control loop or checkpoint reporting.
 *
 * @param tel Pointer to the latest telemetry snapshot
 */
void ui_dashboard_update(const app_telemetry_t *tel);

/**
 * @brief Signal external user activity (e.g. GPIO28 button press) to wake a
 *        sleeping LCD panel or reset its idle sleep countdown.
 *
 * Lockless and non-blocking; safe to invoke from any task context.
 */
void ui_dashboard_notify_activity(void);

/**
 * @brief Orderly stop of the QM HMI worker, QR Canvas, and ESP-GSP runtime
 *        following ESP-GSP Contract 3.
 */
esp_err_t ui_dashboard_stop(void);

#ifdef __cplusplus
}
#endif
