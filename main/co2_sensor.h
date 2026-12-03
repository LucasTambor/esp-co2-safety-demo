/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ShuttleBoard-BME690 Environmental & Bosch BSEC v3.3.0.0 eCO2 Sensor Driver
 * with IEC 60730 Plausibility Diagnostics.
 *
 * Hardware Connection (ESP-SensairShuttle 9+7 Shuttle Board 3.0 Socket):
 *   - I2C SDA : GPIO2  (CONFIG_CO2_I2C_SDA_GPIO)
 *   - I2C SCL : GPIO3  (CONFIG_CO2_I2C_SCL_GPIO)
 *   - BM_CS   : GPIO10 (CONFIG_CO2_SHUTTLE_CS_GPIO)  -> Driven HIGH for I2C mode
 *   - BM_SDO  : GPIO9  (CONFIG_CO2_SHUTTLE_SDO_GPIO) -> Driven LOW for 0x76
 *   - VDD_SENSOR Jumper: 3.3V
 *
 * Non-Blocking Bosch BSEC v3.3.0.0 State Machine:
 *   Because the LP Safety Companion supervises the HP core periodically and
 *   enforces alive checkpoint deadlines, this driver never blocks the
 *   supervision task during BME690 heater windows (100 ms in steady-state LP
 *   mode and up to 2500 ms during BSEC3 power-on conditioning). Instead,
 *   co2_sensor_service() queries bsec_sensor_control(), triggers the requested
 *   measurement, returns immediately on intermediate supervision ticks while
 *   the heater runs, and validates raw readings before invoking bsec_do_steps()
 *   to compute BSEC_OUTPUT_CO2_EQUIVALENT, BSEC_OUTPUT_IAQ, and TVOC.
 *
 * Important Safety Note:
 *   BSEC_OUTPUT_CO2_EQUIVALENT (eCO2) is a VOC-derived equivalent CO2 estimate
 *   from the BME690 metal-oxide (MOX) gas sensor, not a direct NDIR optical CO2
 *   measurement. Do not substitute MOX eCO2 for a calibrated NDIR CO2 sensor in
 *   a real life-safety CO2 detection function.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Sensor plausibility fault bitmask (IEC 60730-1 Annex H).
 */
#define CO2_SENSOR_FAULT_NONE       0x00U
#define CO2_SENSOR_FAULT_I2C_COMM   (1U << 0) /**< I2C NACK / communication failure */
#define CO2_SENSOR_FAULT_CHIP_ID    (1U << 1) /**< Unexpected chip ID (expected 0x61) */
#define CO2_SENSOR_FAULT_GAS_VALID  (1U << 2) /**< BME69X_GASM_VALID_MSK not set */
#define CO2_SENSOR_FAULT_HEAT_STAB  (1U << 3) /**< BME69X_HEAT_STAB_MSK heater unstable */
#define CO2_SENSOR_FAULT_RANGE      (1U << 4) /**< T / RH / P / Gas outside physical limits */
#define CO2_SENSOR_FAULT_STUCK      (1U << 5) /**< Frozen raw values across N samples */
#define CO2_SENSOR_FAULT_BSEC       (1U << 6) /**< Bosch BSEC v3.3.0.0 library error (< BSEC_OK) */

/**
 * @brief Environmental and Bosch BSEC v3.3.0.0 eCO2 snapshot with plausibility metadata.
 */
typedef struct {
    bool initialized;          /**< true once BME690 and Bosch BSEC3 are initialized */
    bool has_valid_sample;     /**< true once at least one plausible BSEC3 sample is acquired */
    bool sample_updated;       /**< true if a new sample was processed on this service call */
    bool plausible;            /**< true if the latest reading passed all IEC 60730 checks */
    uint32_t fault_mask;       /**< Bitmask of CO2_SENSOR_FAULT_* flags */
    uint8_t chip_id;           /**< Read chip ID (0x61 for BME690) */
    uint8_t i2c_addr;          /**< Active I2C address (0x76 or 0x77) */
    uint8_t raw_status;        /**< Raw BME690 status register (NEW_DATA | GASM_VALID | HEAT_STAB) */
    uint8_t iaq_accuracy;      /**< Bosch BSEC3 calibration accuracy status (0..3) */
    uint8_t cal_window_days;   /**< Configured BSEC3 calibration history window in days (4 or 28) */
    bool bsec_run_in_done;     /**< Bosch BSEC3 power-on conditioning status (0=ongoing, 1=done) */
    bool bsec_stab_done;       /**< Bosch BSEC3 initial sensor stabilization status (0/1) */
    uint32_t warmup_elapsed_sec; /**< Elapsed seconds in initial BSEC3 power-on run-in */
    float temperature_c;       /**< BSEC3 sensor-heat-compensated temperature in degrees Celsius */
    float humidity_rh;         /**< BSEC3 sensor-heat-compensated relative humidity in %RH */
    float pressure_hpa;        /**< Barometric pressure in hPa */
    float gas_resistance_ohm;  /**< Raw heated MOX gas resistance in Ohms */
    float gas_baseline_ohm;    /**< BSEC3 T/RH-compensated gas resistance in Ohms */
    float gas_percentage;      /**< BSEC3 gas response percentage (0..100%) */
    uint16_t eco2_ppm;         /**< BSEC3 equivalent CO2 estimate in ppm (BSEC_OUTPUT_CO2_EQUIVALENT) */
    uint16_t iaq_index;        /**< BSEC3 Indoor Air Quality index (0..500, BSEC_OUTPUT_IAQ) */
    uint16_t static_iaq;       /**< BSEC3 unscaled Static IAQ index (BSEC_OUTPUT_STATIC_IAQ) */
    uint16_t tvoc_ppb;         /**< BSEC3 Total VOC equivalent in ppb (BSEC_OUTPUT_TVOC_EQUIVALENT) */
    uint32_t sample_count;     /**< Total valid BSEC3 samples acquired since boot */
    uint32_t stuck_count;      /**< Consecutive identical raw sample counter */
} co2_sensor_reading_t;

/**
 * @brief Initialize ShuttleBoard pins, I2C bus, BME690 sensor, and Bosch BSEC v3.3.0.0.
 *
 * Drives BM_CS (GPIO10) HIGH to select I2C mode and BM_SDO (GPIO9) LOW to
 * select address 0x76 (with automatic fallback check on 0x77), verifies
 * chip_id == 0x61, allocates the BSEC3 instance in PSRAM, loads the native
 * BME690 3.3V / 3s LP IAQ configuration (and saved NVS state if valid),
 * subscribes to virtual outputs, and starts the first non-blocking step.
 *
 * @return ESP_OK on success, ESP_FAIL on communication, chip-ID, or BSEC3 fault
 */
esp_err_t co2_sensor_init(void);

/**
 * @brief Non-blocking periodic service routine for the BME690 + BSEC3 state machine.
 *
 * Safe to call from the supervised main control loop:
 * - Queries bsec_sensor_control() and triggers a measurement when the BSEC3 LP
 *   schedule timestamp (next_call, 3 s cadence) is reached.
 * - Returns immediately while the MOX heater is active so the caller can
 *   continue servicing LP_STATUS and alive checkpoints without delay.
 * - Reads, validates plausibility, and runs bsec_do_steps() once the heating
 *   window completes.
 *
 * @param out Receives the latest sensor reading and plausibility snapshot
 * @return ESP_OK if sensor subsystem is healthy, ESP_FAIL if a plausibility or BSEC3 fault is active
 */
esp_err_t co2_sensor_service(co2_sensor_reading_t *out);

/**
 * @brief Non-intrusive 20 ms I2C0 health probe reading BME690 CHIP_ID (0x61).
 *
 * Used by the QM HMI display sleep state machine immediately after gating the
 * shared V1.0 LCD_3V3 rail (Q2 / GPIO5) to verify that an unpowered CST816S
 * touch IC does not clamp SDA/SCL via ESD protection diodes (SR-9 / SR-12 FFI).
 * Does not disturb ongoing forced-mode heating or fault counters.
 *
 * @return true if BME690 responds with chip_id == 0x61 within 20 ms, false otherwise
 */
bool co2_sensor_check_bus_health(void);

#ifdef __cplusplus
}
#endif
