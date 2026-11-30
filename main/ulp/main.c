/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * LP-core Safety Companion firmware for the Industrial IEC 60730 CO2 Sensor
 * & Fail-Safe Relay Actuator Demo on ESP-SensairShuttle (ESP32-C5).
 *
 * Identical to samples/idf/main/ulp/main.c so that the ESP-BIST library's
 * built-in bist_hd_safe_state() sets s_in_safe_state = true on any LP or HP
 * diagnostic failure, causing bist_hd_companion_loop() to stop feeding the
 * LP Watchdog Timer and trigger a full fail-safe chip reset.
 */

#include "bist_hd_comp_port.h"
#include "bist_hd_companion.h"

/* 120 ms idle interval (~135 ms total supervision period):
 * - Cuts HP BIST_HD_AUDIT_RAM active CPU duty by ~5.4x for 200 mAh battery life.
 * - Incommensurate with 102.4 ms Wi-Fi DTIM beacons so IRQ-masked RAM March
 *   windows never phase-lock onto consecutive beacons.
 * - Paired with CONFIG_ESP_BIST_WDT_TIMEOUT_US=250000 (250 ms) and
 *   CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=6 (~1.06 s total FTTI). */
#define RUNTIME_INTERVAL_US 120000

int main(void)
{
    if (bist_hd_companion_init() != 0) {
        return 0;
    }

    while (1) {
        bist_hd_companion_loop();
        bist_hd_comp_port_delay_us(RUNTIME_INTERVAL_US);
    }

    return 0;
}
