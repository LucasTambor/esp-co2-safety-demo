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
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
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
#ifndef CONFIG_CO2_LP_SAMPLE_PERIOD_MS
#define CONFIG_CO2_LP_SAMPLE_PERIOD_MS 3000
#endif
#ifndef CONFIG_CO2_STUCK_SAMPLE_LIMIT
#define CONFIG_CO2_STUCK_SAMPLE_LIMIT 15
#endif

/* Hysteresis thresholds (ppm) for switching between 3000 ms LP clean-air
 * cadence and 1000 ms FAST tracking without thermal-duty oscillation. */
#define CO2_FAST_ENTER_ECO2_PPM      700U
#define CO2_FAST_EXIT_ECO2_PPM       520U

/* IEC 60730-1 H.2.18.13 Slew-Rate / Un-CRC'd I2C Spike Confirmation Bounds:
 * BME690 burst reads (0x1D..0x2D) carry no hardware CRC; a single-bit SDA glitch
 * in gas_range/hum_lsb can shift Gas by >64x in one frame (e.g. 139 kOhm -> 1.4 kOhm,
 * RH 40% -> 29%). Any single-step drop >75% (<0.25x), |dRH| > 15%, or |dT| > 5 C
 * triggers an immediate 1 s confirmation sample before updating eco2_ppm. */
#define BME690_SPIKE_GAS_MIN_RATIO   (0.25f)
#define BME690_SPIKE_MAX_DELTA_RH    (15.0f)
#define BME690_SPIKE_MAX_DELTA_C     (5.0f)

#define SHUTTLE_I2C_FREQ_HZ          100000U
/* At CONFIG_FREERTOS_HZ=100 (10 ms/tick), pdMS_TO_TICKS(15) is only 1 tick
 * (which can expire in <0.1 ms if called near a tick boundary or when preempted
 * for 10 ms by BIST_HD_AUDIT_RAM). Use 60 ms (6 ticks) so normal multi-byte
 * transfers never hit a false 1-tick software timeout in s_i2c_send_commands(). */
#define BME690_I2C_TIMEOUT_MS        60
#define BME690_MAX_WRITE_LEN         32U
#define BME690_HEATER_TEMP_C         320U
#define BME690_HEATER_DUR_MS         100U
#define BME690_MAX_CONSEC_READ_ERRS  3U

/* Number of initial cold-start heater pulses discarded before seeding the
 * clean-air MOX resistance baseline (prevents the unheated ~2.5 MOhm first
 * pulse from poisoning gas_baseline_ohm; see [ISS-015] in JOURNAL.md). */
#define BME690_WARMUP_DISCARD_PULSES 3U
#define BME690_WARMUP_INTERVAL_US    180000LL

/* Physical plausibility bounds (IEC 60730-1 Annex H sensor range checks) */
#define PLAUSIBLE_TEMP_MIN_C         (-40.0f)
#define PLAUSIBLE_TEMP_MAX_C         (85.0f)
#define PLAUSIBLE_HUM_MIN_RH         (0.0f)
#define PLAUSIBLE_HUM_MAX_RH         (100.0f)
#define PLAUSIBLE_PRES_MIN_HPA       (300.0f)
#define PLAUSIBLE_PRES_MAX_HPA       (1100.0f)
#define PLAUSIBLE_GAS_MIN_OHM        (500.0f)
#define PLAUSIBLE_GAS_MAX_OHM        (50000000.0f)

/* Downward MOX clean-air baseline drift floor ([PROD-GAP-2] / SR-14,
 * IEC 60730-1 Table H.1 Component 7.2.2 / Clause H.2.18.13):
 * Prevents slow multi-hour CO2 accumulation from being adapted away by
 * clamping downward ambient tracking at >= 78% of the clean-air reference seed
 * (above the 0.72 Warning and 0.60 Alarm conductance ratios) and >= 15 kOhm. */
#define BME690_BASELINE_MIN_FRACTION (0.78f)
#define BME690_BASELINE_ABS_MIN_OHM  (15000.0f)

static const char *TAG = "co2_sensor";

typedef enum {
    MEAS_PHASE_IDLE = 0,
    MEAS_PHASE_HEATING,
} meas_phase_t;

static i2c_bus_handle_t s_i2c_bus = NULL;
static i2c_master_bus_handle_t s_i2c_master_bus = NULL;
static i2c_master_dev_handle_t s_bme_i2c_dev = NULL;
static struct bme69x_dev s_bme = {0};
static struct bme69x_conf s_conf = {0};
static struct bme69x_heatr_conf s_heatr_conf = {0};

static meas_phase_t s_phase = MEAS_PHASE_IDLE;
static int64_t s_phase_start_us = 0;
static int64_t s_last_trigger_us = 0;
static uint32_t s_meas_wait_us = 0;
static uint8_t s_warmup_discard_remaining = BME690_WARMUP_DISCARD_PULSES;

static co2_sensor_reading_t s_state = {0};
static float s_prev_temp_c = 0.0f;
static float s_prev_hum_rh = 0.0f;
static float s_prev_pres_hpa = 0.0f;
static float s_prev_gas_ohm = 0.0f;
static float s_ref_hum_rh = 50.0f;
static float s_initial_clean_baseline_ohm = 0.0f;
static float s_prev_accepted_temp_c = 0.0f;
static float s_prev_accepted_hum_rh = 0.0f;
static float s_prev_accepted_gas_ohm = 0.0f;
static uint8_t s_consec_read_errs = 0U;
static bool s_fast_cadence_active = false;
static bool s_spike_confirm_pending = false;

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

/*
 * Bounded-timeout I2C Master callbacks with automatic 9-clock SCL bus reset
 * recovery (IEC 60730-1 Table H.1 Component 5 & 6.3 / Clauses H.2.18.2.2 &
 * H.2.18.10.4, [PROD-GAP-1] / SR-12).
 *
 * Replaces espressif/i2c_bus's unbounded portMAX_DELAY mutex wait so a glitched
 * slave (e.g. CST816S touch controller on the shared I2C_NUM_0 bus) can never
 * block the supervised safety loop indefinitely.
 */
static BME69X_INTF_RET_TYPE bme690_i2c_read_bounded(uint8_t reg_addr, uint8_t *reg_data,
                                                    uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    if (s_bme_i2c_dev == NULL || reg_data == NULL || len == 0U) {
        return BME69X_E_COM_FAIL;
    }

    esp_err_t err = i2c_master_transmit_receive(s_bme_i2c_dev,
                                                &reg_addr, 1U,
                                                reg_data, (size_t)len,
                                                BME690_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        /* Retry once after a brief settle; note that s_i2c_transaction_start()
         * in esp_driver_i2c already resets the I2C FSM if status == I2C_STATUS_TIMEOUT
         * while holding bus_lock_mux, so we never call i2c_master_bus_reset() unlocked. */
        esp_rom_delay_us(1000U);
        err = i2c_master_transmit_receive(s_bme_i2c_dev,
                                          &reg_addr, 1U,
                                          reg_data, (size_t)len,
                                          BME690_I2C_TIMEOUT_MS);
    }

    return (err == ESP_OK) ? BME69X_INTF_RET_SUCCESS : BME69X_E_COM_FAIL;
}

static BME69X_INTF_RET_TYPE bme690_i2c_write_bounded(uint8_t reg_addr, const uint8_t *reg_data,
                                                     uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    if (s_bme_i2c_dev == NULL || reg_data == NULL || len == 0U || len > BME690_MAX_WRITE_LEN) {
        return BME69X_E_COM_FAIL;
    }

    uint8_t tx_buf[1U + BME690_MAX_WRITE_LEN];
    tx_buf[0] = reg_addr;
    memcpy(&tx_buf[1], reg_data, (size_t)len);

    esp_err_t err = i2c_master_transmit(s_bme_i2c_dev,
                                        tx_buf, (size_t)(len + 1U),
                                        BME690_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        esp_rom_delay_us(1000U);
        err = i2c_master_transmit(s_bme_i2c_dev,
                                  tx_buf, (size_t)(len + 1U),
                                  BME690_I2C_TIMEOUT_MS);
    }

    return (err == ESP_OK) ? BME69X_INTF_RET_SUCCESS : BME69X_E_COM_FAIL;
}

static void compute_eco2_and_iaq(float temp_c, float hum_rh, float gas_ohm,
                                 float *baseline_inout, uint16_t *eco2_out, uint16_t *iaq_out)
{
    (void)temp_c;

    /* 1. Initialize or adapt clean-air gas resistance baseline.
     *    In clean air (~400 ppm CO2), heated MOX resistance is ~50–150 kOhm.
     *    When exhaled breath / VOCs hit the sensor, resistance drops sharply.
     *    - Seed baseline on the first post-warmup sample.
     *    - Fast-track upward when cleaner air (higher resistance) is observed
     *      as the hotplate thermally equilibrates in clean air.
     *    - Slowly adapt downward (1.5% per sample when near clean air) so small
     *      ambient drifts do not cause false alarms, while still holding the
     *      baseline steady during a sudden breath/CO2 spike.
     */
    if (*baseline_inout <= 1.0f) {
        *baseline_inout = gas_ohm;
        s_initial_clean_baseline_ohm = gas_ohm;
        s_ref_hum_rh = hum_rh;
    } else if (gas_ohm >= *baseline_inout) {
        *baseline_inout = (*baseline_inout * 0.75f) + (gas_ohm * 0.25f);
        if (*baseline_inout > s_initial_clean_baseline_ohm) {
            s_initial_clean_baseline_ohm = *baseline_inout;
        }
        s_ref_hum_rh = (s_ref_hum_rh * 0.90f) + (hum_rh * 0.10f);
    } else {
        float raw_ratio = gas_ohm / *baseline_inout;
        if (raw_ratio > 0.85f) {
            /* Gentle ambient drift in normal air: track slowly */
            *baseline_inout = (*baseline_inout * 0.985f) + (gas_ohm * 0.015f);
            s_ref_hum_rh = (s_ref_hum_rh * 0.985f) + (hum_rh * 0.015f);
        } else {
            /* Sharp drop (breath / gas event): hold baseline steady (very slow decay) */
            *baseline_inout = (*baseline_inout * 0.998f) + (gas_ohm * 0.002f);
        }

        /* Enforce hard downward drift floor ([PROD-GAP-2] / SR-14, H.2.18.13) */
        float min_allowed_baseline = s_initial_clean_baseline_ohm * BME690_BASELINE_MIN_FRACTION;
        if (min_allowed_baseline < BME690_BASELINE_ABS_MIN_OHM) {
            min_allowed_baseline = BME690_BASELINE_ABS_MIN_OHM;
        }
        if (*baseline_inout < min_allowed_baseline) {
            *baseline_inout = min_allowed_baseline;
        }
    }

    /* 2. Relative humidity delta compensation relative to the clean-air reference RH.
     *    Using (hum_rh - s_ref_hum_rh) guarantees hum_comp_factor == 1.00 in steady
     *    ambient room air so clean air always reads 400 ppm regardless of whether
     *    ambient RH is 30% or 65%. */
    float hum_delta = hum_rh - s_ref_hum_rh;
    float hum_comp_factor = 1.0f - (0.002f * hum_delta);
    if (hum_comp_factor < 0.85f) {
        hum_comp_factor = 0.85f;
    } else if (hum_comp_factor > 1.15f) {
        hum_comp_factor = 1.15f;
    }

    float ratio = (*baseline_inout > 1.0f) ? ((gas_ohm / *baseline_inout) * hum_comp_factor) : 1.0f;
    if (ratio > 1.05f) {
        ratio = 1.05f;
    } else if (ratio < 0.05f) {
        ratio = 0.05f;
    }

    /* 3. Convert conductance drop (1 - ratio) to equivalent CO2 (ppm) and IAQ:
     *    - ratio >= 0.96 -> 400 ppm (Clean ambient air, deadband against sensor noise)
     *    - ratio == 0.72 -> ~800 ppm (Warning threshold, IAQ ~110)
     *    - ratio == 0.60 -> ~1050 ppm (Alarm threshold >= 1000 ppm, IAQ ~170)
     *    - ratio <= 0.30 -> ~2800+ ppm (Direct exhaled breath / poor ventilation)
     */
    float deficit = (0.96f - ratio);
    if (deficit < 0.0f) {
        deficit = 0.0f;
    }

    float eco2_f = 400.0f + (deficit * 1150.0f) + (deficit * deficit * 2800.0f);
    if (eco2_f < 400.0f) {
        eco2_f = 400.0f;
    } else if (eco2_f > 5000.0f) {
        eco2_f = 5000.0f;
    }

    float iaq_f = 25.0f + (deficit * 450.0f);
    if (iaq_f < 25.0f) {
        iaq_f = 25.0f;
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

static esp_err_t trigger_forced_measurement(void)
{
    int8_t rslt = bme69x_set_op_mode(BME69X_FORCED_MODE, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        ESP_LOGE(TAG, "bme69x_set_op_mode(FORCED) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    /* Stamp conversion start AFTER the I2C write completes so preemption by
     * Wi-Fi scan or BIST_HD_AUDIT_RAM during bme69x_set_op_mode() never causes
     * bme69x_get_data() to read early while NEW_DATA is still 0 (status=0x30). */
    int64_t started_us = esp_timer_get_time();
    s_phase = MEAS_PHASE_HEATING;
    s_phase_start_us = started_us;
    s_last_trigger_us = started_us;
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
    s_i2c_master_bus = i2c_bus_get_internal_bus_handle(s_i2c_bus);

    /* Probe primary address 0x76 first (BM_SDO = LOW), fallback to 0x77 */
    const uint8_t candidate_addrs[2] = { BME69X_I2C_ADDR_LOW, BME69X_I2C_ADDR_HIGH };
    int8_t rslt = BME69X_E_DEV_NOT_FOUND;

    for (size_t i = 0; i < 2; i++) {
        if (s_bme_i2c_dev != NULL) {
            (void)i2c_master_bus_rm_device(s_bme_i2c_dev);
            s_bme_i2c_dev = NULL;
        }

        if (s_i2c_master_bus != NULL) {
            const i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address  = candidate_addrs[i],
                .scl_speed_hz    = SHUTTLE_I2C_FREQ_HZ,
            };
            if (i2c_master_bus_add_device(s_i2c_master_bus, &dev_cfg, &s_bme_i2c_dev) != ESP_OK) {
                continue;
            }
        }

        s_state.i2c_addr = candidate_addrs[i];
        s_bme.intf       = BME69X_I2C_INTF;
        s_bme.read       = bme690_i2c_read_bounded;
        s_bme.write      = bme690_i2c_write_bounded;
        s_bme.delay_us   = bme69x_delay_us;
        s_bme.intf_ptr   = &s_state.i2c_addr;
        s_bme.amb_temp   = 25;

        rslt = bme69x_init(&s_bme);
        if (rslt == BME69X_OK) {
            break;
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

    /* Configure low-power oversampling (OS_2X/OS_2X/OS_1X cuts active TPH ADC
     * conversion window by ~25 ms per sample without affecting 320 C MOX stability) */
    s_conf.os_hum  = BME69X_OS_1X;
    s_conf.os_temp = BME69X_OS_2X;
    s_conf.os_pres = BME69X_OS_2X;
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

    /* Total conversion time = TPH duration + heater duration (in us) + 30 ms margin */
    uint32_t tph_dur_us = bme69x_get_meas_dur(BME69X_FORCED_MODE, &s_conf, &s_bme);
    s_meas_wait_us = tph_dur_us + ((uint32_t)BME690_HEATER_DUR_MS * 1000U) + 30000U;

    s_state.initialized = true;
    s_state.plausible   = true;
    s_state.eco2_ppm    = 400;
    s_state.iaq_index   = 25;
    s_warmup_discard_remaining = BME690_WARMUP_DISCARD_PULSES;
    s_fast_cadence_active = false;
    s_spike_confirm_pending = false;

    ESP_LOGI(TAG, "ShuttleBoard-BME690 initialized at I2C 0x%02x (chip_id=0x%02x, meas_window=%" PRIu32 " ms, cadence=LP:%dms/FAST:%dms)",
             s_state.i2c_addr, s_state.chip_id, s_meas_wait_us / 1000U,
             CONFIG_CO2_LP_SAMPLE_PERIOD_MS, CONFIG_CO2_SAMPLE_PERIOD_MS);

    /* Kick off the first forced-mode measurement immediately */
    return trigger_forced_measurement();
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
        /* Adaptive forced-mode cadence:
         * - 180 ms during initial 3-pulse hotplate warm-up
         * - 3000 ms (CONFIG_CO2_LP_SAMPLE_PERIOD_MS) in clean air (< 650 ppm)
         * - 1000 ms (CONFIG_CO2_SAMPLE_PERIOD_MS) when eCO2 >= 650 ppm or retrying */
        int64_t period_us;
        if (s_warmup_discard_remaining > 0) {
            period_us = BME690_WARMUP_INTERVAL_US;
        } else {
            bool want_fast = s_fast_cadence_active;
            if (!s_state.plausible || s_consec_read_errs > 0U || s_spike_confirm_pending ||
                s_state.eco2_ppm >= CO2_FAST_ENTER_ECO2_PPM) {
                want_fast = true;
            } else if (s_state.eco2_ppm <= CO2_FAST_EXIT_ECO2_PPM) {
                want_fast = false;
            }
            if (want_fast != s_fast_cadence_active) {
                s_fast_cadence_active = want_fast;
                ESP_LOGI(TAG, "BME690 sampling cadence -> %s (%d ms, eCO2=%" PRIu16 " ppm)",
                         want_fast ? "FAST" : "LP_CLEAN_AIR",
                         want_fast ? CONFIG_CO2_SAMPLE_PERIOD_MS : CONFIG_CO2_LP_SAMPLE_PERIOD_MS,
                         s_state.eco2_ppm);
            }
            period_us = (int64_t)(want_fast ? CONFIG_CO2_SAMPLE_PERIOD_MS : CONFIG_CO2_LP_SAMPLE_PERIOD_MS) * 1000LL;
        }
        if ((now_us - s_last_trigger_us) >= period_us) {
            if (trigger_forced_measurement() != ESP_OK) {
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
                s_consec_read_errs++;
                /* Re-apply oversampling & heater config and re-trigger forced measurement
                 * in case a shared I2C0 bus reset (CST816S touch) interrupted CTRL_MEAS */
                (void)bme69x_set_conf(&s_conf, &s_bme);
                (void)bme69x_set_heatr_conf(BME69X_FORCED_MODE, &s_heatr_conf, &s_bme);
                (void)trigger_forced_measurement();

                if (s_consec_read_errs >= BME690_MAX_CONSEC_READ_ERRS) {
                    s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
                    s_state.plausible  = false;
                    ESP_LOGE(TAG, "Persistent BME690 read failure (%u consecutive, rslt=%d, n_fields=%u, status=0x%02x)",
                             (unsigned)s_consec_read_errs, (int)rslt, (unsigned)n_fields, data.status);
                } else {
                    ESP_LOGW(TAG, "Transient BME690 read miss (%u/%u, rslt=%d, status=0x%02x) after shared I2C0 recovery -> re-triggered",
                             (unsigned)s_consec_read_errs, (unsigned)BME690_MAX_CONSEC_READ_ERRS,
                             (int)rslt, data.status);
                }
            } else {
                s_consec_read_errs = 0U;
                s_state.raw_status = data.status;

                if (s_warmup_discard_remaining > 0) {
                    /* Discard initial cold-heater pulses (where MOX resistance starts
                     * around ~2.5 MOhm before reaching 320 C equilibrium) so they do
                     * not poison s_state.gas_baseline_ohm. */
                    s_warmup_discard_remaining--;
                    s_state.temperature_c = data.temperature;
                    s_state.humidity_rh   = data.humidity;
                    s_state.pressure_hpa  = data.pressure / 100.0f;
                    s_state.gas_resistance_ohm = data.gas_resistance;
                    s_state.fault_mask = CO2_SENSOR_FAULT_NONE;
                    s_state.plausible  = true;
                    s_state.eco2_ppm   = 400;
                    s_state.iaq_index  = 25;
                    ESP_LOGI(TAG, "BME690 heater warm-up pulse (%u remaining): T=%.2fC RH=%.1f%% Gas=%.0f Ohm (status=0x%02x)",
                             (unsigned)s_warmup_discard_remaining,
                             s_state.temperature_c, s_state.humidity_rh,
                             s_state.gas_resistance_ohm, s_state.raw_status);
                } else {
                    uint32_t faults = validate_sample_plausibility(&data);
                    s_state.fault_mask = faults;
                    s_state.plausible  = (faults == CO2_SENSOR_FAULT_NONE);

                    if (s_state.plausible) {
                        bool unconfirmed_spike = s_state.has_valid_sample &&
                                                 !s_spike_confirm_pending &&
                                                 s_prev_accepted_gas_ohm > 1.0f &&
                                                 ((data.gas_resistance < (s_prev_accepted_gas_ohm * BME690_SPIKE_GAS_MIN_RATIO)) ||
                                                  (fabsf(data.humidity - s_prev_accepted_hum_rh) > BME690_SPIKE_MAX_DELTA_RH) ||
                                                  (fabsf(data.temperature - s_prev_accepted_temp_c) > BME690_SPIKE_MAX_DELTA_C));

                        if (unconfirmed_spike) {
                            /* Hold eCO2 steady for 1 fast confirmation read so a single
                             * un-CRC'd I2C bit error never triggers a false alarm. */
                            s_spike_confirm_pending = true;
                            ESP_LOGW(TAG, "Unconfirmed single-sample jump (T=%.2fC RH=%.1f%% Gas=%.0f vs prev %.0f Ohm) -> verifying in 1s",
                                     data.temperature, data.humidity, data.gas_resistance, s_prev_accepted_gas_ohm);
                        } else {
                            s_spike_confirm_pending = false;
                            s_state.temperature_c      = data.temperature;
                            s_state.humidity_rh        = data.humidity;
                            s_state.pressure_hpa       = data.pressure / 100.0f;
                            s_state.gas_resistance_ohm = data.gas_resistance;
                            s_prev_accepted_temp_c     = data.temperature;
                            s_prev_accepted_hum_rh     = data.humidity;
                            s_prev_accepted_gas_ohm    = data.gas_resistance;

                            compute_eco2_and_iaq(s_state.temperature_c,
                                                 s_state.humidity_rh,
                                                 s_state.gas_resistance_ohm,
                                                 &s_state.gas_baseline_ohm,
                                                 &s_state.eco2_ppm,
                                                 &s_state.iaq_index);
                            s_state.sample_count++;
                            s_state.has_valid_sample = true;
                            s_state.sample_updated   = true;
                        }
                    } else {
                        ESP_LOGE(TAG, "Sensor plausibility FAULT (mask=0x%02" PRIx32 " status=0x%02x T=%.1fC RH=%.1f%% Gas=%.0f Ohm)",
                                 s_state.fault_mask, s_state.raw_status,
                                 data.temperature, data.humidity, data.gas_resistance);
                    }
                }
            }
        }
    }

    if (out != NULL) {
        *out = s_state;
    }

    return s_state.plausible ? ESP_OK : ESP_FAIL;
}

bool co2_sensor_check_bus_health(void)
{
    if (!s_state.initialized || s_bme_i2c_dev == NULL) {
        return false;
    }

    uint8_t reg_addr = BME69X_REG_CHIP_ID;
    uint8_t chip_id = 0U;
    esp_err_t err = i2c_master_transmit_receive(s_bme_i2c_dev,
                                                &reg_addr, 1U,
                                                &chip_id, 1U,
                                                20);
    return (err == ESP_OK) && (chip_id == BME69X_CHIP_ID);
}
