/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * LP-core Safety Companion firmware for the Industrial IEC 60730 CO2 Sensor
 * & Fail-Safe Relay Actuator Demo on ESP-SensairShuttle (ESP32-C5).
 *
 * Responsibilities:
 * 1. Handshake with the HP-core Host Diagnostic Agent (AGENT_READY).
 * 2. Execute Post-Boot BIST (CPU Regs, CSRs, RAM March X, RAM Abraham, Flash CRC).
 * 3. Arm the LP Watchdog Timer (LP WDT) as the hardware fail-safe reset mechanism.
 * 4. Periodically run Runtime BIST (CPU Regs, CSRs, RAM March A, Abraham, Stack Canary).
 * 5. Supervise the HP-core Host via Q&A challenges, IRQ latency checks, alive
 *    checkpoints, and catalog audits (HP CPU, HP CSR, HP RAM).
 * 6. Cease LP WDT feeding and enter safe state on any LP or HP diagnostic failure.
 */

#include <stdbool.h>
#include "bist_hd_comp_port.h"
#include "bist_hd_companion.h"
#include "bist_hd_protocol.h"
#include "bist_log.h"

#define RUNTIME_INTERVAL_US 10000

static const char *TAG = "lp_safety";
static bool s_safe_state_entered = false;

/*
 * Override the weak bist_hd_safe_state() hook from ESP-BIST.
 * When any post-boot BIST, runtime BIST, Q&A challenge, alive checkpoint,
 * or HP catalog audit fails, the LP companion invokes this hook and stops
 * feeding the LP Watchdog Timer, triggering a full fail-safe chip reset.
 */
void bist_hd_safe_state(void)
{
    bist_hd_msg_t notify = {0};

    if (s_safe_state_entered) {
        return;
    }
    s_safe_state_entered = true;

    ESP_LOGE(TAG, "SAFE STATE ENTERED - withholding LP WDT feed");

    notify.type = BIST_HD_MSG_SAFE_STATE_NOTIFY;
    notify.payload = BIST_HD_STATUS_FAIL;
    (void)bist_hd_comp_port_send(&notify);
}

int main(void)
{
    if (bist_hd_companion_init() != 0) {
        /* Post-boot BIST or handshake failed; remain idle until LP WDT resets */
        while (1) {
            bist_hd_comp_port_delay_us(RUNTIME_INTERVAL_US);
        }
    }

    while (1) {
        if (bist_hd_companion_loop() != 0) {
            /* Runtime fault detected; stop looping and wait for LP WDT reset */
            while (1) {
                bist_hd_comp_port_delay_us(RUNTIME_INTERVAL_US);
            }
        }
        bist_hd_comp_port_delay_us(RUNTIME_INTERVAL_US);
    }

    return 0;
}
