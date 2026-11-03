/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "co2_sensor.h"
#include <math.h>
#include <string.h>
#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "i2c_bus.h"
#include "bme69x.h"
#include "common/bme690_common.h"

#ifndef CONFIG_CO2_I2C_SDA_GPIO
#define CONFIG_CO2_I2C_SDA_GPIO 2
#endif
#ifndef CONFIG_CO2_I2C_SCL_GPIO
#define CONFIG_CO2_I2C_SCL_GPIO 3
#endif
#ifndef CONFIG_CO2_SHUTTLE_CS_GPIO
#define CONFIG_CO2_SHUTTLE_CS_GPIO 10
#endif
#ifndef CONFIG_CO2_SHUTTLE_SDO_GPIO
#define CONFIG_CO2_SHUTTLE_SDO_GPIO 9
#endif
#ifndef CONFIG_CO2_SAMPLE_PERIOD_MS
#define CONFIG_CO2_SAMPLE_PERIOD_MS 1000
#endif
#ifndef CONFIG_CO2_STUCK_SAMPLE_LIMIT
#define CONFIG_CO2_STUCK_SAMPLE_LIMIT 15
#endif

#define SHUTTLE_I2C_FREQ_HZ          100000U
#define BME690_HEATER_TEMP_C         320U
#define BME690_HEATER_DUR_MS         100U

/* Physical plausibility bounds (IEC 60730-1 Annex H sensor range checks) */
#define PLAUSIBLE_TEMP_MIN_C         (-40.0f)
#define PLAUSIBLE_TEMP_MAX_C         (85.0f)
#define PLAUSIBLE_HUM_MIN_RH         (0.0f)
#define PLAUSIBLE_HUM_MAX_RH         (100.0f)
#define PLAUSIBLE_PRES_MIN_HPA       (300.0f)
#define PLAUSIBLE_PRES_MAX_HPA       (1100.0f)
#define PLAUSIBLE_GAS_MIN_OHM        (500.0f)
#define PLAUSIBLE_GAS_MAX_OHM        (50000000.0f)

static const char *TAG = "co2_sensor";

typedef enum {
    MEAS_PHASE_IDLE = 0,
    MEAS_PHASE_HEATING,
} meas_phase_t;

static i2c_bus_handle_t s_i2c_bus = NULL;
static struct bme69x_dev s_bme = {0};
static struct bme69x_conf s_conf = {0};
static struct bme69x_heatr_conf s_heatr_conf = {0};

static meas_phase_t s_phase = MEAS_PHASE_IDLE;
static int64_t s_phase_start_us = 0;
static int64_t s_last_trigger_us = 0;
static uint32_t s_meas_wait_us = 0;
static uint8_t s_warmup_discard_remaining = 2;

static co2_sensor_reading_t s_state = {0};
static float s_prev_temp_c = 0.0f;
static float s_prev_hum_rh = 0.0f;
static float s_prev_pres_hpa = 0.0f;
static float s_prev_gas_ohm = 0.0f;

static esp_err_t configure_shuttle_interface_pins(void)
{
    /* On ESP-SensairShuttle:
     * - BM_CS  (GPIO10) HIGH selects I2C mode on the ShuttleBoard daughterboard.
     * - BM_SDO (GPIO9)  LOW  selects primary I2C address 0x76.
     */
    ESP_ERROR_CHECK(gpio_set_level((gpio_num_t)CONFIG_CO2_SHUTTLE_CS_GPIO, 1));
    ESP_ERROR_CHECK(gpio_set_level((gpio_num_t)CONFIG_CO2_SHUTTLE_SDO_GPIO, 0));

    gpio_config_t cs_conf = {
        .pin_bit_mask = (1ULL << CONFIG_CO2_SHUTTLE_CS_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cs_conf));
    ESP_ERROR_CHECK(gpio_set_level((gpio_num_t)CONFIG_CO2_SHUTTLE_CS_GPIO, 1));

    gpio_config_t sdo_conf = {
        .pin_bit_mask = (1ULL << CONFIG_CO2_SHUTTLE_SDO_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&sdo_conf));
    ESP_ERROR_CHECK(gpio_set_level((gpio_num_t)CONFIG_CO2_SHUTTLE_SDO_GPIO, 0));

    return ESP_OK;
}

static void compute_eco2_and_iaq(float temp_c, float hum_rh, float gas_ohm,
                                 float *baseline_inout, uint16_t *eco2_out, uint16_t *iaq_out)
{
    /* 1. Initialize or adapt clean-air gas resistance baseline.
     *    In clean air (~400 ppm CO2), MOX resistance is high. When VOCs / exhaled
     *    breath (CO2 + moisture + reducing gases) hit the heated MOX layer,
     *    resistance drops sharply.
     *    - Fast-track upward when cleaner air is observed.
     *    - Slowly drift downward (0.15% per sample) so the baseline adapts to
     *      ambient room conditions over time.
     */
    if (*baseline_inout <= 1.0f) {
        *baseline_inout = gas_ohm;
    } else if (gas_ohm > *baseline_inout) {
        *baseline_inout = (*baseline_inout * 0.85f) + (gas_ohm * 0.15f);
    } else {
        *baseline_inout = (*baseline_inout * 0.9985f) + (gas_ohm * 0.0015f);
    }

    /* 2. Humidity compensation around 40% RH nominal reference */
    float hum_diff = hum_rh - 40.0f;
    float hum_comp_factor = 1.0f + (0.003f * hum_diff) + (0.002f * (temp_c - 25.0f));
    if (hum_comp_factor < 0.75f) {
        hum_comp_factor = 0.75f;
    } else if (hum_comp_factor > 1.30f) {
        hum_comp_factor = 1.30f;
    }

    float comp_gas = gas_ohm * hum_comp_factor;
    float ratio = (*baseline_inout > 1.0f) ? (comp_gas / *baseline_inout) : 1.0f;
    if (ratio > 1.05f) {
        ratio = 1.05f;
    } else if (ratio < 0.05f) {
        ratio = 0.05f;
    }

    /* 3. Convert conductance increase (1 / ratio) to equivalent CO2 (ppm) and IAQ:
     *    - ratio >= 1.00 -> ~400 ppm (Fresh indoor air, IAQ ~25)
     *    - ratio == 0.70 -> ~800 ppm (Warning threshold, IAQ ~100)
     *    - ratio == 0.58 -> ~1050 ppm (Alarm threshold >= 1000 ppm, IAQ ~155)
     *    - ratio <= 0.25 -> ~3200+ ppm (High exhaled breath / poor ventilation)
     */
    float deficit = (1.0f - ratio);
    if (deficit < 0.0f) {
        deficit = 0.0f;
    }

    float eco2_f = 400.0f + (deficit * 1100.0f) + (deficit * deficit * 2600.0f);
    if (eco2_f < 400.0f) {
        eco2_f = 400.0f;
    } else if (eco2_f > 5000.0f) {
        eco2_f = 5000.0f;
    }

    float iaq_f = 25.0f + (deficit * 450.0f);
    if (iaq_f < 0.0f) {
        iaq_f = 0.0f;
    } else if (iaq_f > 500.0f) {
        iaq_f = 500.0f;
    }

    *eco2_out = (uint16_t)(eco2_f + 0.5f);
    *iaq_out  = (uint16_t)(iaq_f + 0.5f);
}

static uint32_t validate_sample_plausibility(const struct bme69x_data *data)
{
    uint32_t faults = CO2_SENSOR_FAULT_NONE;

    if ((data->status & BME69X_GASM_VALID_MSK) == 0) {
        faults |= CO2_SENSOR_FAULT_GAS_VALID;
    }
    if ((data->status & BME69X_HEAT_STAB_MSK) == 0) {
        faults |= CO2_SENSOR_FAULT_HEAT_STAB;
    }

    float pres_hpa = data->pressure / 100.0f;
    if (isnan(data->temperature) || data->temperature < PLAUSIBLE_TEMP_MIN_C || data->temperature > PLAUSIBLE_TEMP_MAX_C ||
        isnan(data->humidity)    || data->humidity    < PLAUSIBLE_HUM_MIN_RH || data->humidity    > PLAUSIBLE_HUM_MAX_RH ||
        isnan(pres_hpa)          || pres_hpa          < PLAUSIBLE_PRES_MIN_HPA || pres_hpa        > PLAUSIBLE_PRES_MAX_HPA ||
        isnan(data->gas_resistance) || data->gas_resistance < PLAUSIBLE_GAS_MIN_OHM || data->gas_resistance > PLAUSIBLE_GAS_MAX_OHM) {
        faults |= CO2_SENSOR_FAULT_RANGE;
    }

    /* Stuck-at / frozen register detection across consecutive readings */
    if (s_state.sample_count > 0 &&
        data->temperature == s_prev_temp_c &&
        data->humidity == s_prev_hum_rh &&
        pres_hpa == s_prev_pres_hpa &&
        data->gas_resistance == s_prev_gas_ohm) {
        s_state.stuck_count++;
        if (s_state.stuck_count >= (uint32_t)CONFIG_CO2_STUCK_SAMPLE_LIMIT) {
            faults |= CO2_SENSOR_FAULT_STUCK;
        }
    } else {
        s_state.stuck_count = 0;
    }

    s_prev_temp_c   = data->temperature;
    s_prev_hum_rh   = data->humidity;
    s_prev_pres_hpa = pres_hpa;
    s_prev_gas_ohm  = data->gas_resistance;

    return faults;
}

static esp_err_t trigger_forced_measurement(int64_t now_us)
{
    int8_t rslt = bme69x_set_op_mode(BME69X_FORCED_MODE, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        ESP_LOGE(TAG, "bme69x_set_op_mode(FORCED) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    s_phase = MEAS_PHASE_HEATING;
    s_phase_start_us = now_us;
    s_last_trigger_us = now_us;
    return ESP_OK;
}

esp_err_t co2_sensor_init(void)
{
    memset(&s_state, 0, sizeof(s_state));
    ESP_ERROR_CHECK(configure_shuttle_interface_pins());

    if (s_i2c_bus == NULL) {
        i2c_config_t conf = {
            .mode = I2C_MODE_MASTER,
            .sda_io_num = CONFIG_CO2_I2C_SDA_GPIO,
            .scl_io_num = CONFIG_CO2_I2C_SCL_GPIO,
            .sda_pullup_en = true,
            .scl_pullup_en = true,
            .master.clk_speed = SHUTTLE_I2C_FREQ_HZ,
            .clk_flags = 0,
        };
        s_i2c_bus = i2c_bus_create(I2C_NUM_0, &conf);
        if (s_i2c_bus == NULL) {
            s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
            ESP_LOGE(TAG, "Failed to create I2C bus on SDA=GPIO%d, SCL=GPIO%d",
                     CONFIG_CO2_I2C_SDA_GPIO, CONFIG_CO2_I2C_SCL_GPIO);
            return ESP_FAIL;
        }
    }

    bme69x_set_i2c_bus_handle(s_i2c_bus);

    /* Probe primary address 0x76 first (BM_SDO = LOW), fallback to 0x77 */
    const uint8_t candidate_addrs[2] = { BME69X_I2C_ADDR_LOW, BME69X_I2C_ADDR_HIGH };
    int8_t rslt = BME69X_E_DEV_NOT_FOUND;

    for (size_t i = 0; i < 2; i++) {
        bme69x_set_i2c_address(candidate_addrs[i]);
        if (bme69x_interface_init(&s_bme, BME69X_I2C_INTF) == BME69X_OK) {
            rslt = bme69x_init(&s_bme);
            if (rslt == BME69X_OK) {
                s_state.i2c_addr = candidate_addrs[i];
                break;
            }
        }
    }

    if (rslt != BME69X_OK) {
        s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
        ESP_LOGE(TAG, "ShuttleBoard-BME690 not found on I2C (SDA=GPIO%d, SCL=GPIO%d, rslt=%d)",
                 CONFIG_CO2_I2C_SDA_GPIO, CONFIG_CO2_I2C_SCL_GPIO, (int)rslt);
        return ESP_FAIL;
    }

    s_state.chip_id = s_bme.chip_id;
    if (s_bme.chip_id != BME69X_CHIP_ID) {
        s_state.fault_mask = CO2_SENSOR_FAULT_CHIP_ID;
        ESP_LOGE(TAG, "Unexpected sensor chip_id=0x%02x (expected 0x%02x)",
                 s_bme.chip_id, BME69X_CHIP_ID);
        return ESP_FAIL;
    }

    /* Configure oversampling and IIR filter */
    s_conf.os_hum  = BME69X_OS_2X;
    s_conf.os_temp = BME69X_OS_8X;
    s_conf.os_pres = BME69X_OS_4X;
    s_conf.filter  = BME69X_FILTER_SIZE_3;
    s_conf.odr     = BME69X_ODR_NONE;

    rslt = bme69x_set_conf(&s_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
        ESP_LOGE(TAG, "bme69x_set_conf failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    /* Configure 320 C / 100 ms MOX heater profile for forced mode */
    s_heatr_conf.enable     = BME69X_ENABLE;
    s_heatr_conf.heatr_temp = BME690_HEATER_TEMP_C;
    s_heatr_conf.heatr_dur  = BME690_HEATER_DUR_MS;

    rslt = bme69x_set_heatr_conf(BME69X_FORCED_MODE, &s_heatr_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
        ESP_LOGE(TAG, "bme69x_set_heatr_conf failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    /* Total conversion time = TPH duration + heater duration (in us) + 10 ms margin */
    uint32_t tph_dur_us = bme69x_get_meas_dur(BME69X_FORCED_MODE, &s_conf, &s_bme);
    s_meas_wait_us = tph_dur_us + ((uint32_t)BME690_HEATER_DUR_MS * 1000U) + 10000U;

    s_state.initialized = true;
    s_state.plausible   = true;
    s_state.eco2_ppm    = 400;
    s_state.iaq_index   = 25;
    s_warmup_discard_remaining = 2;

    ESP_LOGI(TAG, "ShuttleBoard-BME690 initialized at I2C 0x%02x (chip_id=0x%02x, meas_window=%" PRIu32 " ms)",
             s_state.i2c_addr, s_state.chip_id, s_meas_wait_us / 1000U);

    /* Kick off the first forced-mode measurement immediately */
    return trigger_forced_measurement(esp_timer_get_time());
}

esp_err_t co2_sensor_service(co2_sensor_reading_t *out)
{
    s_state.sample_updated = false;

    if (!s_state.initialized) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        if (out != NULL) {
            *out = s_state;
        }
        return ESP_FAIL;
    }

    int64_t now_us = esp_timer_get_time();

    if (s_phase == MEAS_PHASE_IDLE) {
        int64_t period_us = (int64_t)CONFIG_CO2_SAMPLE_PERIOD_MS * 1000LL;
        if ((now_us - s_last_trigger_us) >= period_us) {
            if (trigger_forced_measurement(now_us) != ESP_OK) {
                if (out != NULL) {
                    *out = s_state;
                }
                return ESP_FAIL;
            }
        }
    } else if (s_phase == MEAS_PHASE_HEATING) {
        if ((now_us - s_phase_start_us) >= (int64_t)s_meas_wait_us) {
            struct bme69x_data data = {0};
            uint8_t n_fields = 0;

            int8_t rslt = bme69x_get_data(BME69X_FORCED_MODE, &data, &n_fields, &s_bme);
            s_phase = MEAS_PHASE_IDLE;

            if (rslt != BME69X_OK || n_fields == 0 || (data.status & BME69X_NEW_DATA_MSK) == 0) {
                s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
                s_state.plausible  = false;
                ESP_LOGE(TAG, "Failed to read BME690 sample (rslt=%d, n_fields=%u, status=0x%02x)",
                         (int)rslt, (unsigned)n_fields, data.status);
            } else {
                s_state.raw_status = data.status;

                /* Allow the first 2 power-on heater pulses to stabilize before enforcing HEAT_STAB fault */
                uint32_t faults = validate_sample_plausibility(&data);
                if (s_warmup_discard_remaining > 0) {
                    s_warmup_discard_remaining--;
                    faults &= ~(CO2_SENSOR_FAULT_HEAT_STAB | CO2_SENSOR_FAULT_GAS_VALID);
                }

                s_state.fault_mask = faults;
                s_state.plausible  = (faults == CO2_SENSOR_FAULT_NONE);
                s_state.temperature_c = data.temperature;
                s_state.humidity_rh   = data.humidity;
                s_state.pressure_hpa  = data.pressure / 100.0f;
                s_state.gas_resistance_ohm = data.gas_resistance;

                if (s_state.plausible) {
                    compute_eco2_and_iaq(s_state.temperature_c,
                                         s_state.humidity_rh,
                                         s_state.gas_resistance_ohm,
                                         &s_state.gas_baseline_ohm,
                                         &s_state.eco2_ppm,
                                         &s_state.iaq_index);
                    s_state.sample_count++;
                    s_state.has_valid_sample = true;
                    s_state.sample_updated   = true;
                } else {
                    ESP_LOGE(TAG, "Sensor plausibility FAULT (mask=0x%02" PRIx32 " status=0x%02x T=%.1fC RH=%.1f%% Gas=%.0f Ohm)",
                             s_state.fault_mask, s_state.raw_status,
                             s_state.temperature_c, s_state.humidity_rh, s_state.gas_resistance_ohm);
                }
            }
        }
    }

    if (out != NULL) {
        *out = s_state;
    }

    return s_state.plausible ? ESP_OK : ESP_FAIL;
}
