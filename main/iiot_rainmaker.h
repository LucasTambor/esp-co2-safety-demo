/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ESP RainMaker IIoT Cloud & BLE Provisioning Module (iiot_rainmaker)
 *
 * Domain Role & Two-Phase Initialization (IEC 60730-1 Class B Safety Isolation):
 *  - Phase 1 (iiot_nvs_init):
 *      Initializes NVS Flash, reads the factory MAC address, and pre-computes
 *      the BLE Provisioning Service Name (PROV_xxxxxx), Proof-of-Possession
 *      (PoP), and QR Code JSON payload before app_controller_init() starts
 *      the LP Safety Companion.
 *  - Phase 2 (iiot_rainmaker_start_after_app_init):
 *      Spawned in a dedicated background task ONLY AFTER app_controller_init()
 *      has completed the LP Post-Boot BIST handshake, peripheral self-tests,
 *      and initial warmup loops. Executes app_network_init(),
 *      esp_rmaker_node_init(), device/param creation, standard services,
 *      esp_rmaker_start(), and app_network_start(POP_TYPE_MAC).
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "app_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Phase 1: Initialize NVS Flash and pre-compute the BLE Provisioning
 *        QR Code payload (PROV_xxxxxx, PoP, Node ID) for immediate display
 *        on LCD Screen 2 without starting Wi-Fi, BLE, or RainMaker yet.
 *
 * @return ESP_OK on success
 */
esp_err_t iiot_nvs_init(void);

/**
 * @brief Phase 2: Start Wi-Fi/BLE network stack, ESP RainMaker agent, and
 *        BLE provisioning / Wi-Fi connection asynchronously in a background
 *        task AFTER app_controller_init() has completed safety initialization.
 *
 * @return ESP_OK on success
 */
esp_err_t iiot_rainmaker_start_after_app_init(void);

/**
 * @brief Non-blocking periodic IIoT service routine called from the main loop.
 *
 * Copies the latest QR code / cloud connection status into tel->iiot for the
 * LCD dashboard, immediately queues push alerts on safety state transitions,
 * and queues batched parameter reports every CONFIG_CO2_IIOT_REPORT_PERIOD_SEC.
 *
 * @param tel Pointer to the application telemetry structure (tel->iiot is updated)
 */
void iiot_rainmaker_service(app_telemetry_t *tel);

/**
 * @brief Request a Wi-Fi credential reset to re-enter BLE QR provisioning mode.
 */
esp_err_t iiot_rainmaker_reset_wifi(void);

#ifdef __cplusplus
}
#endif
