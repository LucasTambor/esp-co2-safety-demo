/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Supervised QM Application Controller (app_controller)
 *
 * Domain Role (per ESP-BIST Host Diagnostics Trust Model):
 *  - LP-Core Safety Companion (bist_hd_companion): The ONLY safety supervisor.
 *    Schedules LP BIST, Q&A challenges, and HP catalog audits (CPU, CSR, RAM),
 *    verifies checkpoint deadlines, and owns global safe-state decisions
 *    (bist_hd_safe_state() + 50 ms LP WDT hardware reset).
 *  - HP-Core Host Diagnostic Agent (bist_hd_agent): Background worker task that
 *    collaborates with the LP companion (answers Q&A challenges, executes
 *    DIAG_REQ audits, flushes pending checkpoints, and queues LP_STATUS frames).
 *  - HP-Core Application Controller (this module): The supervised entity.
 *    Executes the product control loop (ShuttleBoard-BME690 eCO2 sensing,
 *    hysteresis comparator, GPIO4 relay control + pad readback check), reports
 *    alive checkpoints via bist_hd_checkpoint_reached() ONLY when application
 *    peripherals (sensor + relay I/O) are plausible, and collects read-only
 *    LP_STATUS / audit telemetry for HMI display and logging.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "relay_actuator.h"
#include "co2_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Application process controller states (supervised entity).
 */
typedef enum {
    APP_STATE_INIT = 0,          /**< Startup peripheral init; relay de-energized (LOW) */
    APP_STATE_NORMAL,            /**< eCO2 < Warning; relay energized (HIGH) */
    APP_STATE_WARNING,           /**< Warning <= eCO2 < Alarm; relay energized (HIGH) */
    APP_STATE_CO2_ALARM,         /**< eCO2 >= Alarm (or in hysteresis band); relay de-energized (LOW) */
    APP_STATE_PERIPH_FAULT,      /**< Sensor/Relay I/O fault or injected hang; relay LOW, ckpt withheld */
} app_state_t;

/**
 * @brief LP <-> HP Mailbox communication status for HMI display.
 */
typedef enum {
    LP_LINK_HANDSHAKE = 0,       /**< Waiting for AGENT_READY / Post-Boot LP_STATUS */
    LP_LINK_ACTIVE,              /**< Receiving Runtime LP_STATUS & emitting alive checkpoints */
    LP_LINK_CKPT_WITHHELD,       /**< App stopped emitting checkpoints; LP companion will trigger LP WDT reset */
    LP_LINK_TIMEOUT,             /**< No LP_STATUS received within mailbox timeout */
} lp_link_state_t;

/**
 * @brief ESP RainMaker IIoT connectivity & provisioning state for HMI Screen 2.
 */
typedef enum {
    IIOT_STATE_INIT = 0,         /**< Initializing NVS / Wi-Fi / RainMaker node */
    IIOT_STATE_PROVISIONING,     /**< BLE Provisioning active; QR code ready to scan */
    IIOT_STATE_CLAIMING,         /**< Assisted Claiming in progress with RainMaker app */
    IIOT_STATE_WIFI_CONNECTING,  /**< Provisioned; connecting to Wi-Fi 6 AP */
    IIOT_STATE_CLOUD_CONNECTED,  /**< Connected to ESP RainMaker MQTT broker (TLS) */
    IIOT_STATE_DISCONNECTED,     /**< Disconnected from Wi-Fi or MQTT; retrying */
} iiot_cloud_state_t;

/**
 * @brief ESP RainMaker provisioning QR payload & cloud status snapshot for HMI.
 */
typedef struct {
    iiot_cloud_state_t state;    /**< Current provisioning / cloud state */
    bool provisioned;            /**< true once Wi-Fi credentials are saved in NVS */
    bool qr_valid;               /**< true when qr_payload holds a scannable BLE QR JSON */
    char qr_payload[160];        /**< JSON payload for lv_qrcode ({"ver":"v1","name":...}) */
    char service_name[32];       /**< BLE provisioning name (e.g. PROV_xxxxxx) */
    char pop[16];                /**< Proof-of-Possession pin (e.g. abcd1234) */
    char node_id[32];            /**< ESP RainMaker unique Node ID (MAC-based) */
    char status_msg[48];         /**< Human-readable status line for Screen 2 */
} app_iiot_telemetry_t;

/**
 * @brief Application-level peripheral fault bitmask (triggers checkpoint withholding).
 */
#define APP_FAULT_NONE               0x0000U
#define APP_FAULT_RELAY_READBACK     (1U << 0) /**< GPIO4 physical pad readback disagreed with commanded state */
#define APP_FAULT_SENSOR_PLAUS       (1U << 1) /**< BME690 communication, heater, range, or stuck fault */
#define APP_FAULT_INJECTED_HANG      (1U << 2) /**< User button long-press injected checkpoint starvation */
#define APP_FAULT_DATA_CORRUPTION    (1U << 3) /**< Bitwise-inverted shadow redundancy mismatch (.dram0.bss) */

/**
 * @brief Bitwise-inverted shadow-copy redundancy record for safety-critical state
 *        and threshold variables residing in .dram0.bss (below _heap_start).
 *
 * Implements IEC 60730-1 Edition 5.1 Table H.1 Component 4.2 & 5.1
 * (Clause H.2.19.4.2 One-bit redundancy / H.2.18.15 Reciprocal comparison, SR-11).
 */
typedef struct {
    uint32_t state_inv;                  /**< ~(uint32_t)s_tel.state */
    uint32_t app_fault_mask_inv;         /**< ~s_tel.app_fault_mask */
    uint16_t warning_threshold_ppm_inv;  /**< (uint16_t)~s_tel.warning_threshold_ppm */
    uint16_t alarm_threshold_ppm_inv;    /**< (uint16_t)~s_tel.alarm_threshold_ppm */
    uint16_t recovery_threshold_ppm_inv; /**< (uint16_t)~s_tel.recovery_threshold_ppm */
} app_safety_shadow_t;

/**
 * @brief Read-only LP-Core BIST status telemetry (reported by LP companion via LP_STATUS).
 */
typedef struct {
    bool postboot_received;      /**< true once BIST_HD_BIT_POSTBOOT frame received */
    bool postboot_all_pass;      /**< true if all expected post-boot bits were set */
    uint32_t postboot_raw_mask;  /**< Raw 32-bit post-boot LP_STATUS payload (e.g. 0x8000005B) */
    bool pb_cpu_reg;             /**< Post-boot LP CPU registers test bit */
    bool pb_cpu_csr;             /**< Post-boot LP CSR registers test bit */
    bool pb_ram_march_x;         /**< Post-boot LP SRAM full March-X bit */
    bool pb_ram_abraham;         /**< Post-boot LP SRAM full Abraham bit */
    bool pb_flash_crc;           /**< Post-boot LP Flash IEEE 802.3 CRC32 bit */

    bool runtime_all_pass;       /**< true if latest runtime LP_STATUS mask has all bits set */
    uint32_t runtime_raw_mask;   /**< Latest 32-bit runtime LP_STATUS payload (e.g. 0x40000067) */
    bool rt_cpu_reg;             /**< Runtime LP CPU registers test bit */
    bool rt_cpu_csr;             /**< Runtime LP CSR registers test bit */
    bool rt_ram_march_a;         /**< Runtime LP SRAM windowed March-A bit */
    bool rt_ram_abraham;         /**< Runtime LP SRAM windowed Abraham bit */
    bool rt_stack_canary;        /**< Runtime LP stack sentinel canary bit */
} app_lp_bist_telemetry_t;

/**
 * @brief Read-only HP-Core Host Diagnostics catalog audit telemetry (from bist_hd_agent_audit_get).
 */
typedef struct {
    bool cpu_valid;              /**< true once BIST_HD_AUDIT_CPU has run at least once */
    bool cpu_pass;               /**< true if latest HP CPU audit status == BIST_HD_STATUS_OK */
    uint32_t cpu_duration_ms;    /**< Latest HP CPU audit duration in ms */

    bool csr_valid;              /**< true once BIST_HD_AUDIT_CSR has run at least once */
    bool csr_pass;               /**< true if latest HP CSR audit status == BIST_HD_STATUS_OK */
    uint32_t csr_duration_ms;    /**< Latest HP CSR audit duration in ms */

    bool ram_valid;              /**< true once BIST_HD_AUDIT_RAM has run at least once */
    bool ram_pass;               /**< true if latest HP RAM March-A status == BIST_HD_STATUS_OK */
    uint32_t ram_duration_ms;    /**< Latest HP RAM March-A duration in ms */

    bool qa_and_irq_ok;          /**< true while LP companion continues issuing runtime status */
    bool all_audits_pass;        /**< true if CPU, CSR, and RAM audits have run and passed */
} app_hp_audit_telemetry_t;

/**
 * @brief Complete application, LP/HP telemetry, mailbox, sensor, and relay snapshot for HMI.
 */
typedef struct {
    app_state_t state;                    /**< Current application controller state */
    lp_link_state_t lp_link_state;        /**< LP <-> HP mailbox communication state */
    uint32_t app_fault_mask;              /**< Bitmask of APP_FAULT_* peripheral faults */
    bool alarm_manual_latch_waiting;      /**< true if eCO2 recovered below hysteresis but waiting for button ack */
    bool fault_injection_active;          /**< true if user triggered simulated host hang via long press */

    /* LP <-> HP Mailbox Communication Counters */
    uint32_t loop_count;                  /**< Total application control cycles executed */
    uint32_t lp_rx_count;                 /**< Total LP_STATUS frames received from LP companion */
    uint32_t ckpt_tx_count;               /**< Total alive checkpoints queued via bist_hd_checkpoint_reached() */
    uint32_t last_lp_msg_age_ms;          /**< Milliseconds elapsed since last LP_STATUS frame */

    /* Threshold Configuration Snapshot */
    uint16_t warning_threshold_ppm;       /**< CONFIG_CO2_WARNING_THRESHOLD_PPM */
    uint16_t alarm_threshold_ppm;         /**< CONFIG_CO2_ALARM_THRESHOLD_PPM */
    uint16_t recovery_threshold_ppm;      /**< CONFIG_CO2_ALARM_THRESHOLD_PPM - CONFIG_CO2_HYSTERESIS_PPM */

    /* Read-Only ESP-BIST Telemetry (for HMI & Serial Reporting) */
    app_lp_bist_telemetry_t lp_bist;      /**< Decoded LP Post-Boot and Runtime BIST status */
    app_hp_audit_telemetry_t hp_audit;    /**< HP CPU, CSR, and RAM audit results & durations */

    /* Sensor, Actuator & IIoT Cloud Snapshots */
    co2_sensor_reading_t sensor;          /**< Latest BME690 eCO2, T, RH, P, Gas & plausibility status */
    relay_actuator_status_t relay;        /**< Latest GPIO4 relay state & physical pad readback status */
    app_iiot_telemetry_t iiot;            /**< Latest ESP RainMaker QR code & cloud connection status */
} app_telemetry_t;

/**
 * @brief Human-readable name for an app_state_t value.
 */
const char *app_state_to_str(app_state_t state);

/**
 * @brief Human-readable name for an lp_link_state_t value.
 */
const char *lp_link_state_to_str(lp_link_state_t link_state);

/**
 * @brief Human-readable name for an iiot_cloud_state_t value.
 */
const char *iiot_cloud_state_to_str(iiot_cloud_state_t cloud_state);

/**
 * @brief Initialize the Supervised Application Controller:
 *  1. Initialize fail-safe relay on GPIO4 in de-energized LOW state.
 *  2. Initialize active-LOW user button on GPIO28.
 *  3. Boot LP Safety Companion and start HP Host Diagnostic Agent (bist_hd_agent_start).
 *  4. Wait for LP companion Post-Boot LP_STATUS frame.
 *  5. Run GPIO4 stuck-high self-test and initialize ShuttleBoard-BME690.
 *  6. Run initial control loops and transition to APP_STATE_NORMAL (GPIO4 = HIGH).
 *
 * @param telemetry_out Optional pointer to receive the post-init telemetry snapshot
 * @return ESP_OK on success, ESP_FAIL if peripheral initialization failed
 */
esp_err_t app_controller_init(app_telemetry_t *telemetry_out);

/**
 * @brief Execute one supervised application control cycle.
 *
 * Waits for the next Runtime LP_STATUS frame from the LP companion (for read-only
 * telemetry and loop pacing), polls the user button, services the non-blocking
 * BME690 sensor state machine, evaluates the eCO2 hysteresis state machine,
 * drives and verifies GPIO4 relay readback, reads HP catalog audit telemetry
 * from HDA, and calls bist_hd_checkpoint_reached() if and only if application
 * peripherals (sensor + relay I/O) are plausible.
 *
 * Note: The LP Safety Companion owns global safe-state decisions. If any LP BIST,
 * HP catalog audit, Q&A challenge, or checkpoint deadline fails, the LP companion
 * independently enters bist_hd_safe_state() and resets the SoC via the LP WDT.
 *
 * @param telemetry_out Receives the updated telemetry snapshot for logging / HMI
 * @return ESP_OK when application peripherals are healthy,
 *         ESP_FAIL when an application peripheral fault is withholding checkpoints
 */
esp_err_t app_controller_step(app_telemetry_t *telemetry_out);

/**
 * @brief Acknowledge a cleared CO2 alarm latch (also bound to short press on GPIO28).
 */
void app_controller_acknowledge_alarm(void);

/**
 * @brief Inject a simulated HP control-loop hang (withholds checkpoints so LP companion
 *        detects checkpoint starvation and triggers an LP WDT hardware reset).
 */
void app_controller_inject_hang_fault(void);

/**
 * @brief Safely update the eCO2 warning and alarm thresholds from a remote IIoT
 *        client (ESP RainMaker), enforcing IEC 60730 physical bounds and hysteresis
 *        separation (warning_ppm >= 450, alarm_ppm <= 4500, and
 *        alarm_ppm >= warning_ppm + CONFIG_CO2_HYSTERESIS_PPM).
 *
 * @param warning_ppm New warning setpoint in ppm (or 0 to keep current warning_ppm)
 * @param alarm_ppm   New alarm trip setpoint in ppm (or 0 to keep current alarm_ppm)
 * @param out_warn    Optional pointer to receive the active warning threshold
 * @param out_alarm   Optional pointer to receive the active alarm threshold
 * @return ESP_OK if valid and applied, ESP_ERR_INVALID_ARG if rejected by safety clamp
 */
esp_err_t app_controller_set_thresholds(uint16_t warning_ppm,
                                        uint16_t alarm_ppm,
                                        uint16_t *out_warn,
                                        uint16_t *out_alarm);

#ifdef __cplusplus
}
#endif
