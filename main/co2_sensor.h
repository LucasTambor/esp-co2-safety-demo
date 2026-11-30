/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ShuttleBoard-BME690 Environmental & eCO2 Sensor Driver with IEC 60730
 * Plausibility Diagnostics.
 *
 * Hardware Connection (ESP-SensairShuttle 9+7 Shuttle Board 3.0 Socket):
 *   - I2C SDA : GPIO2  (CONFIG_CO2_I2C_SDA_GPIO)
 *   - I2C SCL : GPIO3  (CONFIG_CO2_I2C_SCL_GPIO)
 *   - BM_CS   : GPIO10 (CONFIG_CO2_SHUTTLE_CS_GPIO)  -> Driven HIGH for I2C mode
 *   - BM_SDO  : GPIO9  (CONFIG_CO2_SHUTTLE_SDO_GPIO) -> Driven LOW for 0x76
 *   - VDD_SENSOR Jumper: 3.3V
 *
 * Non-Blocking Forced-Mode State Machine:
 *   Because the LP Safety Companion supervises the HP core every ~10 ms and
 *   requires alive checkpoints within CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS,
 *   this driver never blocks the supervision task for the ~140 ms heater duration.
 *   Instead, co2_sensor_service() triggers a forced measurement, returns
 *   immediately on intermediate supervision ticks while the heater stabilizes,
 *   and reads/validates the sample once the measurement window has elapsed.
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

/**
 * @brief Environmental and eCO2 measurement snapshot with plausibility metadata.
 */
typedef struct {
    bool initialized;          /**< true once BME690 is initialized on I2C */
    bool has_valid_sample;     /**< true once at least one plausible sample is acquired */
    bool sample_updated;       /**< true if a new sample was read on this service call */
    bool plausible;            /**< true if the latest reading passed all IEC 60730 checks */
    uint32_t fault_mask;       /**< Bitmask of CO2_SENSOR_FAULT_* flags */
    uint8_t chip_id;           /**< Read chip ID (0x61 for BME690) */
    uint8_t i2c_addr;          /**< Active I2C address (0x76 or 0x77) */
    uint8_t raw_status;        /**< Raw BME690 status register (NEW_DATA | GASM_VALID | HEAT_STAB) */
    float temperature_c;       /**< Compensated temperature in degrees Celsius */
    float humidity_rh;         /**< Compensated relative humidity in %RH */
    float pressure_hpa;        /**< Compensated barometric pressure in hPa */
    float gas_resistance_ohm;  /**< Heated MOX gas resistance in Ohms */
    float gas_baseline_ohm;    /**< Adaptive clean-air gas resistance baseline in Ohms */
    uint16_t eco2_ppm;         /**< Humidity-compensated equivalent CO2 in ppm (400..5000) */
    uint16_t iaq_index;        /**< Indoor Air Quality index (0..500) */
    uint32_t sample_count;     /**< Total valid samples acquired since boot */
    uint32_t stuck_count;      /**< Consecutive identical raw sample counter */
} co2_sensor_reading_t;

/**
 * @brief Initialize ShuttleBoard pins, I2C bus, and the BME690 sensor.
 *
 * Drives BM_CS (GPIO10) HIGH to select I2C mode and BM_SDO (GPIO9) LOW to
 * select address 0x76 (with automatic fallback check on 0x77), verifies
 * chip_id == 0x61, and configures oversampling and the 320 C gas heater.
 *
 * @return ESP_OK on success, ESP_FAIL on communication or chip-ID fault
 */
esp_err_t co2_sensor_init(void);

/**
 * @brief Non-blocking periodic service routine for the BME690 state machine.
 *
 * Safe to call from the 10 ms ESP-BIST supervision loop:
 * - Starts a forced-mode measurement when CONFIG_CO2_SAMPLE_PERIOD_MS elapses.
 * - Returns immediately while the heater is warming up so the caller can
 *   continue servicing LP_STATUS and alive checkpoints without delay.
 * - Reads, validates plausibility, and updates eCO2 once the heating window
 *   completes.
 *
 * @param out Receives the latest sensor reading and plausibility snapshot
 * @return ESP_OK if sensor subsystem is healthy, ESP_FAIL if a plausibility fault is active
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
