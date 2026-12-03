/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "co2_sensor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "i2c_bus.h"
#include "bme69x.h"
#include "common/bme690_common.h"
#include "bsec_datatypes.h"
#include "bsec_interface.h"
#include "bsec_iaq.h"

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
#ifndef CONFIG_CO2_STUCK_SAMPLE_LIMIT
#define CONFIG_CO2_STUCK_SAMPLE_LIMIT 15
#endif
#ifndef CONFIG_CO2_WARNING_THRESHOLD_PPM
#define CONFIG_CO2_WARNING_THRESHOLD_PPM 800
#endif
#ifndef CONFIG_CO2_BSEC_TEMP_OFFSET_DECICELSIUS
#define CONFIG_CO2_BSEC_TEMP_OFFSET_DECICELSIUS 0
#endif
#ifndef CONFIG_CO2_BSEC_STATE_SAVE_MIN
#define CONFIG_CO2_BSEC_STATE_SAVE_MIN 360
#endif

/* IEC 60730-1 H.2.18.13 Slew-Rate / Un-CRC'd I2C Spike Confirmation Bounds:
 * BME690 burst reads (0x1D..0x2D) carry no hardware CRC; a single-bit SDA glitch
 * in gas_range/hum_lsb can shift Gas by >64x in one frame (e.g. 139 kOhm -> 1.4 kOhm,
 * RH 40% -> 29%). When operating at a steady heater profile, any single-step drop
 * >75% (<0.25x), |dRH| > 15%, or |dT| > 5 C triggers an immediate forced re-read
 * before passing inputs to bsec_do_steps(). */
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
#define BME690_CONV_MARGIN_US        30000U
#define BME690_MAX_CONSEC_READ_ERRS  3U

/* Physical plausibility bounds (IEC 60730-1 Annex H sensor range checks).
 * BME690 calc_gas_resistance() full-scale ADC ceiling at gas_range=0 is 102.4 MOhm. */
#define PLAUSIBLE_TEMP_MIN_C         (-40.0f)
#define PLAUSIBLE_TEMP_MAX_C         (85.0f)
#define PLAUSIBLE_HUM_MIN_RH         (0.0f)
#define PLAUSIBLE_HUM_MAX_RH         (100.0f)
#define PLAUSIBLE_PRES_MIN_HPA       (300.0f)
#define PLAUSIBLE_PRES_MAX_HPA       (1100.0f)
#define PLAUSIBLE_GAS_MIN_OHM        (100.0f)
#define PLAUSIBLE_GAS_MAX_OHM        (105000000.0f)

/* Bosch BSEC v3.3.0.0 NVS calibration state storage (QM priority-2 worker) */
#define BSEC3_NVS_NAMESPACE          "bsec3"
#define BSEC3_NVS_KEY_STATE          "state"
#define BSEC3_NVS_BLOB_MAGIC         0x42533330UL /* "BS30" */
#define BSEC3_NVS_TASK_PRIO          2U
#define BSEC3_NVS_TASK_STACK         3072U
#define BSEC3_NVS_SETTLE_DELAY_MS    1200U

typedef struct {
    uint32_t magic;
    uint8_t  ver_major;
    uint8_t  ver_minor;
    uint8_t  ver_major_bugfix;
    uint8_t  ver_minor_bugfix;
    uint16_t state_len;
    uint8_t  iaq_accuracy;
    uint8_t  operating_age_28d;
    uint8_t  state[BSEC_MAX_STATE_BLOB_SIZE];
    uint8_t  pad[3];
    uint32_t crc32;
} bsec3_nvs_blob_t;

typedef enum {
    MEAS_PHASE_IDLE = 0,
    MEAS_PHASE_FORCED_HEATING,
    MEAS_PHASE_PARALLEL_RUNNING,
} meas_phase_t;

static const char *TAG = "co2_sensor";

static i2c_bus_handle_t s_i2c_bus = NULL;
static i2c_master_bus_handle_t s_i2c_master_bus = NULL;
static i2c_master_dev_handle_t s_bme_i2c_dev = NULL;
static struct bme69x_dev s_bme = {0};
static struct bme69x_conf s_conf = {0};
static struct bme69x_heatr_conf s_heatr_conf = {0};

static void *s_bsec_inst = NULL;
static uint8_t *s_bsec_work_buf = NULL;
static bsec_version_t s_bsec_ver = {0};
static bsec_bme_settings_t s_bsec_settings = {0};
static int64_t s_next_bsec_call_ns = 0;
static int64_t s_last_do_steps_ns = 0;

static meas_phase_t s_phase = MEAS_PHASE_IDLE;
static uint8_t s_current_op_mode = BME69X_SLEEP_MODE;
static int64_t s_init_time_us = 0;
static int64_t s_phase_start_us = 0;
static uint32_t s_meas_wait_us = 0;

static co2_sensor_reading_t s_state = {0};
static float s_prev_temp_c = 0.0f;
static float s_prev_hum_rh = 0.0f;
static float s_prev_pres_hpa = 0.0f;
static float s_prev_gas_ohm = 0.0f;

static float s_prev_accepted_temp_c = 0.0f;
static float s_prev_accepted_hum_rh = 0.0f;
static float s_prev_accepted_gas_ohm = 0.0f;
static uint16_t s_prev_accepted_htr_temp_c = 0U;
static uint16_t s_prev_accepted_htr_dur_ms = 0U;
static uint16_t s_prev_cmd_htr_temp_c = 0U;
static uint16_t s_prev_cmd_htr_dur_ms = 0U;
static uint16_t s_active_cmd_htr_temp_c = 0U;
static uint16_t s_active_cmd_htr_dur_ms = 0U;

static uint8_t s_consec_read_errs = 0U;
static bool s_spike_confirm_pending = false;

/* Background NVS state persistence state */
static portMUX_TYPE s_bsec_nvs_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_bsec_nvs_task = NULL;
static bsec3_nvs_blob_t s_staged_nvs_blob = {0};
static uint32_t s_staged_nvs_gen = 0U;
static uint32_t s_saved_nvs_gen = 0U;
static int64_t s_last_state_save_us = 0;
static uint8_t s_best_saved_accuracy = 0U;
static volatile bool s_bsec_nvs_fault_inhibit = false;

static uint32_t compute_bsec_blob_crc(const bsec3_nvs_blob_t *blob)
{
    return esp_rom_crc32_le(0U,
                            (const uint8_t *)blob,
                            offsetof(bsec3_nvs_blob_t, crc32));
}

static void *alloc_psram_preferred(size_t size)
{
    void *ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ptr == NULL) {
        ptr = malloc(size);
    }
    return ptr;
}

static uint8_t current_operating_age_flag(void)
{
#if CONFIG_CO2_BSEC_OPERATING_AGE_28D
    return 1U;
#else
    return 0U;
#endif
}

static void bsec_nvs_saver_task(void *arg)
{
    (void)arg;

    while (1) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* Settle window ensures a developing peripheral fault resets via LP WDT
         * without initiating flash erase/write operations. */
        vTaskDelay(pdMS_TO_TICKS(BSEC3_NVS_SETTLE_DELAY_MS));

        if (s_bsec_nvs_fault_inhibit) {
            continue;
        }

        bsec3_nvs_blob_t snap;
        uint32_t gen = 0U;

        portENTER_CRITICAL(&s_bsec_nvs_mux);
        gen  = s_staged_nvs_gen;
        snap = s_staged_nvs_blob;
        portEXIT_CRITICAL(&s_bsec_nvs_mux);

        if (gen == s_saved_nvs_gen || s_bsec_nvs_fault_inhibit) {
            continue;
        }

        snap.crc32 = compute_bsec_blob_crc(&snap);

        nvs_handle_t handle = 0;
        if (nvs_open(BSEC3_NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
            if (!s_bsec_nvs_fault_inhibit) {
                esp_err_t err = nvs_set_blob(handle, BSEC3_NVS_KEY_STATE, &snap, sizeof(snap));
                if (err == ESP_OK && !s_bsec_nvs_fault_inhibit) {
                    err = nvs_commit(handle);
                }
                if (err == ESP_OK) {
                    s_saved_nvs_gen = gen;
                    ESP_LOGI(TAG, "Saved Bosch BSEC3 calibration state to NVS (%u bytes, accuracy=%u)",
                             (unsigned)snap.state_len, (unsigned)snap.iaq_accuracy);
                } else {
                    ESP_LOGW(TAG, "BSEC3 NVS state commit failed: %s", esp_err_to_name(err));
                }
            }
            nvs_close(handle);
        }
    }
}

static void try_restore_bsec_state_from_nvs(void)
{
    nvs_handle_t handle = 0;
    if (nvs_open(BSEC3_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }

    bsec3_nvs_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(handle, BSEC3_NVS_KEY_STATE, &blob, &len);
    nvs_close(handle);

    if (err != ESP_OK || len != sizeof(blob)) {
        return;
    }

    if (blob.magic != BSEC3_NVS_BLOB_MAGIC ||
        blob.ver_major != s_bsec_ver.major ||
        blob.ver_minor != s_bsec_ver.minor ||
        blob.ver_major_bugfix != s_bsec_ver.major_bugfix ||
        blob.ver_minor_bugfix != s_bsec_ver.minor_bugfix ||
        blob.operating_age_28d != current_operating_age_flag() ||
        blob.state_len == 0U ||
        blob.state_len > BSEC_MAX_STATE_BLOB_SIZE ||
        compute_bsec_blob_crc(&blob) != blob.crc32) {
        ESP_LOGW(TAG, "Ignoring invalid or mismatched BSEC3 state blob in NVS");
        return;
    }

    bsec_library_return_t rslt = bsec_set_state(s_bsec_inst,
                                                blob.state,
                                                blob.state_len,
                                                s_bsec_work_buf,
                                                BSEC_MAX_WORKBUFFER_SIZE);
    if (rslt == BSEC_OK) {
        s_best_saved_accuracy = blob.iaq_accuracy;
        ESP_LOGI(TAG, "Restored Bosch BSEC3 calibration state from NVS (%u bytes, saved_acc=%u)",
                 (unsigned)blob.state_len, (unsigned)blob.iaq_accuracy);
    } else {
        ESP_LOGW(TAG, "bsec_set_state rejected saved NVS blob (status=%d)", (int)rslt);
    }
}

static void maybe_stage_bsec_state_save(int64_t now_us)
{
#if CONFIG_CO2_BSEC_STATE_SAVE_MIN > 0
    if (s_bsec_nvs_task == NULL || s_bsec_inst == NULL || s_bsec_work_buf == NULL ||
        s_bsec_nvs_fault_inhibit || s_state.iaq_accuracy < 1U) {
        return;
    }

    const int64_t save_period_us = (int64_t)CONFIG_CO2_BSEC_STATE_SAVE_MIN * 60LL * 1000000LL;
    bool accuracy_upgraded = (s_state.iaq_accuracy >= 2U) &&
                             (s_state.iaq_accuracy > s_best_saved_accuracy);
    bool period_elapsed = (now_us - s_last_state_save_us) >= save_period_us;

    if (!accuracy_upgraded && !period_elapsed) {
        return;
    }

    uint8_t state_buf[BSEC_MAX_STATE_BLOB_SIZE] = {0};
    uint32_t state_len = 0U;
    bsec_library_return_t rslt = bsec_get_state(s_bsec_inst,
                                                0U,
                                                state_buf,
                                                sizeof(state_buf),
                                                s_bsec_work_buf,
                                                BSEC_MAX_WORKBUFFER_SIZE,
                                                &state_len);
    if (rslt != BSEC_OK || state_len == 0U || state_len > BSEC_MAX_STATE_BLOB_SIZE) {
        ESP_LOGW(TAG, "bsec_get_state failed: status=%d len=%" PRIu32, (int)rslt, state_len);
        return;
    }

    portENTER_CRITICAL(&s_bsec_nvs_mux);
    memset(&s_staged_nvs_blob, 0, sizeof(s_staged_nvs_blob));
    s_staged_nvs_blob.magic             = BSEC3_NVS_BLOB_MAGIC;
    s_staged_nvs_blob.ver_major         = s_bsec_ver.major;
    s_staged_nvs_blob.ver_minor         = s_bsec_ver.minor;
    s_staged_nvs_blob.ver_major_bugfix  = s_bsec_ver.major_bugfix;
    s_staged_nvs_blob.ver_minor_bugfix  = s_bsec_ver.minor_bugfix;
    s_staged_nvs_blob.state_len         = (uint16_t)state_len;
    s_staged_nvs_blob.iaq_accuracy      = s_state.iaq_accuracy;
    s_staged_nvs_blob.operating_age_28d = current_operating_age_flag();
    memcpy(s_staged_nvs_blob.state, state_buf, state_len);
    s_staged_nvs_gen++;
    portEXIT_CRITICAL(&s_bsec_nvs_mux);

    s_last_state_save_us = now_us;
    if (s_state.iaq_accuracy > s_best_saved_accuracy) {
        s_best_saved_accuracy = s_state.iaq_accuracy;
    }
    xTaskNotifyGive(s_bsec_nvs_task);
#else
    (void)now_us;
#endif
}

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
 * Bounded-timeout I2C Master callbacks with automatic retry
 * (IEC 60730-1 Table H.1 Component 5 & 6.3 / Clauses H.2.18.2.2 &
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

static esp_err_t init_bosch_bsec3(void)
{
    const size_t inst_size = bsec_get_instance_size();
    if (inst_size == 0U) {
        ESP_LOGE(TAG, "bsec_get_instance_size() returned 0");
        return ESP_FAIL;
    }

    if (s_bsec_inst == NULL) {
        s_bsec_inst = alloc_psram_preferred(inst_size);
        if (s_bsec_inst == NULL) {
            ESP_LOGE(TAG, "Failed to allocate %u-byte BSEC3 instance", (unsigned)inst_size);
            return ESP_FAIL;
        }
    }
    memset(s_bsec_inst, 0, inst_size);

    if (s_bsec_work_buf == NULL) {
        s_bsec_work_buf = (uint8_t *)alloc_psram_preferred(BSEC_MAX_WORKBUFFER_SIZE);
        if (s_bsec_work_buf == NULL) {
            ESP_LOGE(TAG, "Failed to allocate %u-byte BSEC3 work buffer",
                     (unsigned)BSEC_MAX_WORKBUFFER_SIZE);
            return ESP_FAIL;
        }
    }

    bsec_library_return_t status = bsec_init(s_bsec_inst);
    if (status != BSEC_OK) {
        ESP_LOGE(TAG, "bsec_init() failed: %d", (int)status);
        return ESP_FAIL;
    }

    memset(&s_bsec_ver, 0, sizeof(s_bsec_ver));
    (void)bsec_get_version(s_bsec_inst, &s_bsec_ver);

    status = bsec_set_configuration(s_bsec_inst,
                                    bsec_config_iaq,
                                    sizeof(bsec_config_iaq),
                                    s_bsec_work_buf,
                                    BSEC_MAX_WORKBUFFER_SIZE);
    if (status < BSEC_OK) {
        ESP_LOGE(TAG, "bsec_set_configuration() failed: %d", (int)status);
        return ESP_FAIL;
    }
    if (status > BSEC_OK) {
        ESP_LOGW(TAG, "bsec_set_configuration() warning: %d", (int)status);
    }

    try_restore_bsec_state_from_nvs();

    /* Note: BSEC_OUTPUT_BREATH_VOC_EQUIVALENT is legacy in BSEC3 IAQ mode;
     * subscribe to BSEC_OUTPUT_TVOC_EQUIVALENT (ppb) per Bosch BSEC3 LP spec. */
    const bsec_sensor_configuration_t requested_virtual_sensors[] = {
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_IAQ },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_STATIC_IAQ },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_CO2_EQUIVALENT },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_TVOC_EQUIVALENT },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_RAW_PRESSURE },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_RAW_GAS },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_COMPENSATED_GAS },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_GAS_PERCENTAGE },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_STABILIZATION_STATUS },
        { BSEC_SAMPLE_RATE_LP, BSEC_OUTPUT_RUN_IN_STATUS },
    };
    bsec_sensor_configuration_t required_sensor_settings[BSEC_MAX_PHYSICAL_SENSOR];
    uint8_t n_required = BSEC_MAX_PHYSICAL_SENSOR;

    status = bsec_update_subscription(
        s_bsec_inst,
        requested_virtual_sensors,
        (uint8_t)(sizeof(requested_virtual_sensors) / sizeof(requested_virtual_sensors[0])),
        required_sensor_settings,
        &n_required);
    if (status < BSEC_OK) {
        ESP_LOGE(TAG, "bsec_update_subscription() failed: %d", (int)status);
        return ESP_FAIL;
    }
    if (status > BSEC_OK) {
        ESP_LOGW(TAG, "bsec_update_subscription() warning: %d", (int)status);
    }

#if CONFIG_CO2_BSEC_STATE_SAVE_MIN > 0
    if (s_bsec_nvs_task == NULL) {
        /* Keep NVS saver stack in internal SRAM so spi_flash cache-disable checks pass */
        BaseType_t ok = xTaskCreate(bsec_nvs_saver_task,
                                    "bsec3_nvs",
                                    BSEC3_NVS_TASK_STACK,
                                    NULL,
                                    BSEC3_NVS_TASK_PRIO,
                                    &s_bsec_nvs_task);
        if (ok != pdPASS) {
            s_bsec_nvs_task = NULL;
            ESP_LOGW(TAG, "Could not spawn bsec3_nvs background task; continuing without NVS saves");
        }
    }
#endif

    ESP_LOGI(TAG, "Bosch BSEC v%u.%u.%u.%u initialized (inst=%u B in PSRAM, profile=bme690_iaq_33v_3s_%s, inputs=%u)",
             (unsigned)s_bsec_ver.major,
             (unsigned)s_bsec_ver.minor,
             (unsigned)s_bsec_ver.major_bugfix,
             (unsigned)s_bsec_ver.minor_bugfix,
             (unsigned)inst_size,
#if CONFIG_CO2_BSEC_OPERATING_AGE_28D
             "28d",
#else
             "4d",
#endif
             (unsigned)n_required);

    return ESP_OK;
}

static uint32_t validate_sample_plausibility(const struct bme69x_data *data)
{
    uint32_t faults = CO2_SENSOR_FAULT_NONE;
    const bool gas_expected = (s_bsec_settings.run_gas != 0U);

    if (gas_expected && (data->status & BME69X_GASM_VALID_MSK) == 0U) {
        faults |= CO2_SENSOR_FAULT_GAS_VALID;
    }

    /* Require BME69X_HEAT_STAB_MSK on all steady-profile gas measurements.
     * During BSEC3 power-on conditioning (htrD stepping 2500 -> 1500 -> ... -> 100 ms),
     * allow heater-profile transitions to thermally equilibrate. */
    const bool steady_heater =
        (s_prev_cmd_htr_temp_c != 0U) &&
        (s_active_cmd_htr_temp_c == s_prev_cmd_htr_temp_c) &&
        (s_active_cmd_htr_dur_ms  == s_prev_cmd_htr_dur_ms);

    if (gas_expected && steady_heater && (data->status & BME69X_HEAT_STAB_MSK) == 0U) {
        faults |= CO2_SENSOR_FAULT_HEAT_STAB;
    }

    float pres_hpa = data->pressure / 100.0f;
    if (isnan(data->temperature) || data->temperature < PLAUSIBLE_TEMP_MIN_C || data->temperature > PLAUSIBLE_TEMP_MAX_C ||
        isnan(data->humidity)    || data->humidity    < PLAUSIBLE_HUM_MIN_RH || data->humidity    > PLAUSIBLE_HUM_MAX_RH ||
        isnan(pres_hpa)          || pres_hpa          < PLAUSIBLE_PRES_MIN_HPA || pres_hpa        > PLAUSIBLE_PRES_MAX_HPA) {
        faults |= CO2_SENSOR_FAULT_RANGE;
    }

    if (gas_expected &&
        (isnan(data->gas_resistance) ||
         data->gas_resistance < PLAUSIBLE_GAS_MIN_OHM ||
         data->gas_resistance > PLAUSIBLE_GAS_MAX_OHM)) {
        faults |= CO2_SENSOR_FAULT_RANGE;
    }

    /* Stuck-at / frozen register detection across consecutive readings */
    if (s_state.sample_count > 0U &&
        data->temperature == s_prev_temp_c &&
        data->humidity == s_prev_hum_rh &&
        pres_hpa == s_prev_pres_hpa &&
        (!gas_expected || data->gas_resistance == s_prev_gas_ohm)) {
        s_state.stuck_count++;
        if (s_state.stuck_count >= (uint32_t)CONFIG_CO2_STUCK_SAMPLE_LIMIT) {
            faults |= CO2_SENSOR_FAULT_STUCK;
        }
    } else {
        s_state.stuck_count = 0U;
    }

    s_prev_temp_c   = data->temperature;
    s_prev_hum_rh   = data->humidity;
    s_prev_pres_hpa = pres_hpa;
    if (gas_expected) {
        s_prev_gas_ohm = data->gas_resistance;
    }

    return faults;
}

static esp_err_t apply_and_trigger_forced_measurement(void)
{
    int8_t rslt = bme69x_set_op_mode(BME69X_SLEEP_MODE, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_op_mode(SLEEP) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    rslt = bme69x_set_conf(&s_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_conf failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    rslt = bme69x_set_heatr_conf(BME69X_FORCED_MODE, &s_heatr_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_heatr_conf(FORCED) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    uint32_t tph_dur_us = bme69x_get_meas_dur(BME69X_FORCED_MODE, &s_conf, &s_bme);
    uint32_t heatr_dur_us = (s_heatr_conf.enable == BME69X_ENABLE)
                                ? ((uint32_t)s_heatr_conf.heatr_dur * 1000U)
                                : 0U;
    s_meas_wait_us = tph_dur_us + heatr_dur_us + BME690_CONV_MARGIN_US;

    rslt = bme69x_set_op_mode(BME69X_FORCED_MODE, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_op_mode(FORCED) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    /* Stamp conversion start AFTER the I2C write completes so preemption by
     * Wi-Fi scan or BIST_HD_AUDIT_RAM during bme69x_set_op_mode() never causes
     * bme69x_get_data() to read early while NEW_DATA is still 0. */
    s_phase_start_us  = esp_timer_get_time();
    s_current_op_mode = BME69X_FORCED_MODE;
    s_phase           = MEAS_PHASE_FORCED_HEATING;
    return ESP_OK;
}

static esp_err_t apply_and_start_parallel_mode(void)
{
    s_conf.os_hum  = s_bsec_settings.humidity_oversampling;
    s_conf.os_temp = s_bsec_settings.temperature_oversampling;
    s_conf.os_pres = s_bsec_settings.pressure_oversampling;
    s_conf.filter  = BME69X_FILTER_OFF;
    s_conf.odr     = BME69X_ODR_NONE;

    int8_t rslt = bme69x_set_conf(&s_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_conf(PARALLEL) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    uint32_t tph_ms = bme69x_get_meas_dur(BME69X_PARALLEL_MODE, &s_conf, &s_bme) / 1000U;
    uint16_t shared_dur = (tph_ms < 140U) ? (uint16_t)(140U - tph_ms) : 1U;

    memset(&s_heatr_conf, 0, sizeof(s_heatr_conf));
    s_heatr_conf.enable           = BME69X_ENABLE;
    s_heatr_conf.heatr_temp_prof  = s_bsec_settings.heater_temperature_profile;
    s_heatr_conf.heatr_dur_prof   = s_bsec_settings.heater_duration_profile;
    s_heatr_conf.shared_heatr_dur = shared_dur;
    s_heatr_conf.profile_len      = s_bsec_settings.heater_profile_len;

    rslt = bme69x_set_heatr_conf(BME69X_PARALLEL_MODE, &s_heatr_conf, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_heatr_conf(PARALLEL) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    rslt = bme69x_set_op_mode(BME69X_PARALLEL_MODE, &s_bme);
    if (rslt != BME69X_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bme69x_set_op_mode(PARALLEL) failed: %d", (int)rslt);
        return ESP_FAIL;
    }

    s_current_op_mode = BME69X_PARALLEL_MODE;
    s_phase           = MEAS_PHASE_PARALLEL_RUNNING;
    return ESP_OK;
}

static esp_err_t run_bsec_fusion(const struct bme69x_data *data, int64_t sample_us)
{
    int64_t sample_ns = sample_us * 1000LL;
    if (sample_ns <= s_last_do_steps_ns) {
        sample_ns = s_last_do_steps_ns + 1000LL;
    }
    s_last_do_steps_ns = sample_ns;

    const float heat_offset_c = (float)CONFIG_CO2_BSEC_TEMP_OFFSET_DECICELSIUS * 0.1f;
    bsec_input_t inputs[BSEC_MAX_PHYSICAL_SENSOR];
    uint8_t n_inputs = 0U;

    memset(inputs, 0, sizeof(inputs));

    if ((s_bsec_settings.process_data & BSEC_PROCESS_TEMPERATURE) != 0U) {
        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = data->temperature;
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_TEMPERATURE;
        n_inputs++;

        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = heat_offset_c;
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_HEATSOURCE;
        n_inputs++;
    }

    if ((s_bsec_settings.process_data & BSEC_PROCESS_HUMIDITY) != 0U) {
        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = data->humidity;
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_HUMIDITY;
        n_inputs++;
    }

    if ((s_bsec_settings.process_data & BSEC_PROCESS_PRESSURE) != 0U) {
        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = data->pressure; /* Pa */
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_PRESSURE;
        n_inputs++;
    }

    if ((s_bsec_settings.process_data & BSEC_PROCESS_GAS) != 0U &&
        (data->status & BME69X_GASM_VALID_MSK) != 0U) {
        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = data->gas_resistance;
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_GASRESISTOR;
        n_inputs++;
    }

    if ((s_bsec_settings.process_data & BSEC_PROCESS_PROFILE_PART) != 0U &&
        (data->status & BME69X_GASM_VALID_MSK) != 0U) {
        inputs[n_inputs].time_stamp        = sample_ns;
        inputs[n_inputs].signal            = (s_current_op_mode == BME69X_FORCED_MODE) ? 0.0f : (float)data->gas_index;
        inputs[n_inputs].signal_dimensions = 1U;
        inputs[n_inputs].sensor_id         = BSEC_INPUT_PROFILE_PART;
        n_inputs++;
    }

    /* IEC 60730-1 H.2.18.13 / SR-14 Baseline Adaptation Guard:
     * Value 1 disables IAQ baseline adaptation (with 10 s holdoff on recovery)
     * while eCO2 >= Warning so sustained elevated gas cannot be adapted away. */
    inputs[n_inputs].time_stamp        = sample_ns;
    inputs[n_inputs].signal            = (s_state.eco2_ppm >= (uint16_t)CONFIG_CO2_WARNING_THRESHOLD_PPM) ? 1.0f : 0.0f;
    inputs[n_inputs].signal_dimensions = 1U;
    inputs[n_inputs].sensor_id         = BSEC_INPUT_DISABLE_BASELINE_TRACKER;
    n_inputs++;

    bsec_output_t outputs[BSEC_NUMBER_OUTPUTS];
    uint8_t n_outputs = BSEC_NUMBER_OUTPUTS;
    memset(outputs, 0, sizeof(outputs));

    bsec_library_return_t status = bsec_do_steps(s_bsec_inst, inputs, n_inputs, outputs, &n_outputs);
    if (status < BSEC_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_BSEC;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bsec_do_steps() error: %d", (int)status);
        return ESP_FAIL;
    }
    if (status > BSEC_OK) {
        ESP_LOGW(TAG, "bsec_do_steps() warning: %d", (int)status);
    }

    /* Seed raw environmental values first; heat-compensated BSEC3 outputs refine them below */
    s_state.temperature_c      = data->temperature;
    s_state.humidity_rh        = data->humidity;
    s_state.pressure_hpa       = data->pressure / 100.0f;
    s_state.gas_resistance_ohm = data->gas_resistance;
    s_bme.amb_temp             = (int8_t)lroundf(data->temperature);

    for (uint8_t i = 0U; i < n_outputs; i++) {
        const float sig = outputs[i].signal;
        switch (outputs[i].sensor_id) {
        case BSEC_OUTPUT_CO2_EQUIVALENT: {
            float clamped = sig;
            if (isnan(clamped) || clamped < 400.0f) {
                clamped = 400.0f;
            } else if (clamped > 40000.0f) {
                clamped = 40000.0f;
            }
            s_state.eco2_ppm     = (uint16_t)(clamped + 0.5f);
            s_state.iaq_accuracy = outputs[i].accuracy;
            break;
        }
        case BSEC_OUTPUT_IAQ: {
            float clamped = sig;
            if (isnan(clamped) || clamped < 0.0f) {
                clamped = 0.0f;
            } else if (clamped > 500.0f) {
                clamped = 500.0f;
            }
            s_state.iaq_index    = (uint16_t)(clamped + 0.5f);
            s_state.iaq_accuracy = outputs[i].accuracy;
            break;
        }
        case BSEC_OUTPUT_STATIC_IAQ: {
            float clamped = sig;
            if (isnan(clamped) || clamped < 0.0f) {
                clamped = 0.0f;
            } else if (clamped > 5000.0f) {
                clamped = 5000.0f;
            }
            s_state.static_iaq = (uint16_t)(clamped + 0.5f);
            break;
        }
        case BSEC_OUTPUT_TVOC_EQUIVALENT: {
            float clamped = sig;
            if (isnan(clamped) || clamped < 0.0f) {
                clamped = 0.0f;
            } else if (clamped > 65000.0f) {
                clamped = 65000.0f;
            }
            s_state.tvoc_ppb = (uint16_t)(clamped + 0.5f);
            break;
        }
        case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:
            if (!isnan(sig)) {
                s_state.temperature_c = sig;
                s_bme.amb_temp = (int8_t)lroundf(sig);
            }
            break;
        case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:
            if (!isnan(sig)) {
                s_state.humidity_rh = sig;
            }
            break;
        case BSEC_OUTPUT_RAW_PRESSURE:
            if (!isnan(sig) && sig > 0.0f) {
                s_state.pressure_hpa = sig / 100.0f;
            }
            break;
        case BSEC_OUTPUT_RAW_GAS:
            if (!isnan(sig) && sig > 0.0f) {
                s_state.gas_resistance_ohm = sig;
            }
            break;
        case BSEC_OUTPUT_COMPENSATED_GAS:
            /* BSEC_OUTPUT_COMPENSATED_GAS is log10(R_comp_ohm) */
            if (!isnan(sig) && sig > 0.0f && sig < 10.0f) {
                s_state.gas_baseline_ohm = powf(10.0f, sig);
            }
            break;
        case BSEC_OUTPUT_GAS_PERCENTAGE:
            if (!isnan(sig) && sig >= 0.0f) {
                s_state.gas_percentage = sig;
            }
            break;
        case BSEC_OUTPUT_STABILIZATION_STATUS:
            s_state.bsec_stab_done = (sig >= 0.5f);
            break;
        case BSEC_OUTPUT_RUN_IN_STATUS:
            s_state.bsec_run_in_done = (sig >= 0.5f);
            break;
        default:
            break;
        }
    }

    if (s_state.gas_baseline_ohm <= 1.0f) {
        s_state.gas_baseline_ohm = s_state.gas_resistance_ohm;
    }

    s_state.sample_count++;
    s_state.has_valid_sample = true;
    s_state.sample_updated   = true;

    maybe_stage_bsec_state_save(sample_us);
    return ESP_OK;
}

static esp_err_t schedule_bsec_step(int64_t now_us)
{
    int64_t now_ns = now_us * 1000LL;
    bsec_library_return_t bsec_status = bsec_sensor_control(s_bsec_inst, now_ns, &s_bsec_settings);
    if (bsec_status < BSEC_OK) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_BSEC;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        ESP_LOGE(TAG, "bsec_sensor_control() error: %d", (int)bsec_status);
        return ESP_FAIL;
    }
    if (bsec_status > BSEC_OK) {
        ESP_LOGW(TAG, "bsec_sensor_control() warning: %d", (int)bsec_status);
    }

    s_next_bsec_call_ns = s_bsec_settings.next_call;

    if (s_bsec_settings.op_mode == BME69X_SLEEP_MODE) {
        if (s_current_op_mode != BME69X_SLEEP_MODE) {
            (void)bme69x_set_op_mode(BME69X_SLEEP_MODE, &s_bme);
            s_current_op_mode = BME69X_SLEEP_MODE;
        }
        s_phase = MEAS_PHASE_IDLE;
        return ESP_OK;
    }

    if (s_bsec_settings.op_mode == BME69X_PARALLEL_MODE) {
        if (s_current_op_mode != BME69X_PARALLEL_MODE) {
            return apply_and_start_parallel_mode();
        }
        if (s_bsec_settings.trigger_measurement != 0U) {
            struct bme69x_data fields[3] = {0};
            uint8_t n_fields = 0U;
            int8_t rslt = bme69x_get_data(BME69X_PARALLEL_MODE, fields, &n_fields, &s_bme);
            if (rslt == BME69X_OK && n_fields > 0U) {
                for (uint8_t i = 0U; i < n_fields; i++) {
                    s_state.raw_status = fields[i].status;
                    uint32_t faults = validate_sample_plausibility(&fields[i]);
                    s_state.fault_mask = faults;
                    s_state.plausible  = (faults == CO2_SENSOR_FAULT_NONE);
                    if (!s_state.plausible) {
                        s_bsec_nvs_fault_inhibit = true;
                        return ESP_FAIL;
                    }
                    if (run_bsec_fusion(&fields[i], esp_timer_get_time()) != ESP_OK) {
                        return ESP_FAIL;
                    }
                }
            }
        }
        return ESP_OK;
    }

    if (s_bsec_settings.trigger_measurement == 0U) {
        return ESP_OK;
    }

    s_conf.os_hum  = s_bsec_settings.humidity_oversampling;
    s_conf.os_temp = s_bsec_settings.temperature_oversampling;
    s_conf.os_pres = s_bsec_settings.pressure_oversampling;
    s_conf.filter  = BME69X_FILTER_OFF;
    s_conf.odr     = BME69X_ODR_NONE;

    s_prev_cmd_htr_temp_c   = s_active_cmd_htr_temp_c;
    s_prev_cmd_htr_dur_ms   = s_active_cmd_htr_dur_ms;
    s_active_cmd_htr_temp_c = (s_bsec_settings.run_gas != 0U) ? s_bsec_settings.heater_temperature : 0U;
    s_active_cmd_htr_dur_ms  = (s_bsec_settings.run_gas != 0U) ? s_bsec_settings.heater_duration : 0U;

    memset(&s_heatr_conf, 0, sizeof(s_heatr_conf));
    s_heatr_conf.enable     = (s_bsec_settings.run_gas != 0U) ? BME69X_ENABLE : BME69X_DISABLE;
    s_heatr_conf.heatr_temp = s_bsec_settings.heater_temperature;
    s_heatr_conf.heatr_dur  = s_bsec_settings.heater_duration;

    return apply_and_trigger_forced_measurement();
}

esp_err_t co2_sensor_init(void)
{
    memset(&s_state, 0, sizeof(s_state));
    s_bsec_nvs_fault_inhibit = false;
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

    for (size_t i = 0U; i < 2U; i++) {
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

    if (init_bosch_bsec3() != ESP_OK) {
        s_state.fault_mask = CO2_SENSOR_FAULT_BSEC;
        return ESP_FAIL;
    }

    s_phase                    = MEAS_PHASE_IDLE;
    s_current_op_mode          = BME69X_SLEEP_MODE;
    s_next_bsec_call_ns        = 0;
    s_last_do_steps_ns         = 0;
    s_prev_cmd_htr_temp_c      = 0U;
    s_prev_cmd_htr_dur_ms      = 0U;
    s_active_cmd_htr_temp_c    = 0U;
    s_active_cmd_htr_dur_ms    = 0U;
    s_prev_accepted_htr_temp_c = 0U;
    s_prev_accepted_htr_dur_ms = 0U;
    s_prev_accepted_gas_ohm    = 0.0f;
    s_consec_read_errs         = 0U;
    s_spike_confirm_pending    = false;
    int64_t init_now_us        = esp_timer_get_time();
    s_init_time_us             = init_now_us;
    s_last_state_save_us       = init_now_us;

    s_state.initialized     = true;
    s_state.plausible       = true;
    s_state.cal_window_days = (current_operating_age_flag() != 0U) ? 28U : 4U;
    s_state.eco2_ppm        = 500U;
    s_state.iaq_index       = 50U;
    s_state.static_iaq      = 50U;
    s_state.tvoc_ppb        = 50U;

    ESP_LOGI(TAG, "ShuttleBoard-BME690 initialized at I2C 0x%02x (chip_id=0x%02x, BSEC v%u.%u.%u.%u BME690 LP 3s)",
             s_state.i2c_addr, s_state.chip_id,
             (unsigned)s_bsec_ver.major, (unsigned)s_bsec_ver.minor,
             (unsigned)s_bsec_ver.major_bugfix, (unsigned)s_bsec_ver.minor_bugfix);

    /* Kick off the first BSEC3-scheduled measurement non-blockingly */
    return schedule_bsec_step(esp_timer_get_time());
}

esp_err_t co2_sensor_service(co2_sensor_reading_t *out)
{
    s_state.sample_updated = false;

    if (!s_state.initialized || s_bsec_inst == NULL) {
        s_state.fault_mask |= CO2_SENSOR_FAULT_I2C_COMM;
        s_state.plausible = false;
        s_bsec_nvs_fault_inhibit = true;
        if (out != NULL) {
            *out = s_state;
        }
        return ESP_FAIL;
    }

    int64_t now_us = esp_timer_get_time();
    if (!s_state.bsec_run_in_done && s_state.iaq_accuracy == 0U && now_us >= s_init_time_us) {
        s_state.warmup_elapsed_sec = (uint32_t)((now_us - s_init_time_us) / 1000000LL);
    }

    if (s_phase == MEAS_PHASE_IDLE || s_phase == MEAS_PHASE_PARALLEL_RUNNING) {
        if ((now_us * 1000LL) >= s_next_bsec_call_ns) {
            if (schedule_bsec_step(now_us) != ESP_OK) {
                if (out != NULL) {
                    *out = s_state;
                }
                return ESP_FAIL;
            }
        }
    } else if (s_phase == MEAS_PHASE_FORCED_HEATING) {
        if ((now_us - s_phase_start_us) >= (int64_t)s_meas_wait_us) {
            struct bme69x_data data = {0};
            uint8_t n_fields = 0U;

            int8_t rslt = bme69x_get_data(BME69X_FORCED_MODE, &data, &n_fields, &s_bme);
            s_phase = MEAS_PHASE_IDLE;

            if (rslt != BME69X_OK || n_fields == 0U || (data.status & BME69X_NEW_DATA_MSK) == 0U) {
                s_consec_read_errs++;
                /* Re-apply current BSEC3 oversampling & heater config and re-trigger
                 * forced measurement in case shared I2C0 recovery interrupted CTRL_MEAS. */
                (void)apply_and_trigger_forced_measurement();

                if (s_consec_read_errs >= BME690_MAX_CONSEC_READ_ERRS) {
                    s_state.fault_mask = CO2_SENSOR_FAULT_I2C_COMM;
                    s_state.plausible  = false;
                    s_bsec_nvs_fault_inhibit = true;
                    ESP_LOGE(TAG, "Persistent BME690 read failure (%u consecutive, rslt=%d, n_fields=%u, status=0x%02x)",
                             (unsigned)s_consec_read_errs, (int)rslt, (unsigned)n_fields, data.status);
                } else {
                    ESP_LOGW(TAG, "Transient BME690 read miss (%u/%u, rslt=%d, status=0x%02x) -> re-triggered",
                             (unsigned)s_consec_read_errs, (unsigned)BME690_MAX_CONSEC_READ_ERRS,
                             (int)rslt, data.status);
                }
            } else {
                s_consec_read_errs = 0U;
                s_state.raw_status = data.status;

                uint32_t faults = validate_sample_plausibility(&data);
                s_state.fault_mask = faults;
                s_state.plausible  = (faults == CO2_SENSOR_FAULT_NONE);

                if (s_state.plausible) {
                    const bool same_heater_profile =
                        (s_heatr_conf.heatr_temp == s_prev_accepted_htr_temp_c) &&
                        (s_heatr_conf.heatr_dur  == s_prev_accepted_htr_dur_ms);

                    bool unconfirmed_spike =
                        s_state.has_valid_sample &&
                        !s_spike_confirm_pending &&
                        same_heater_profile &&
                        s_prev_accepted_gas_ohm > 1.0f &&
                        (((s_bsec_settings.run_gas != 0U) &&
                          (data.gas_resistance < (s_prev_accepted_gas_ohm * BME690_SPIKE_GAS_MIN_RATIO))) ||
                         (fabsf(data.humidity - s_prev_accepted_hum_rh) > BME690_SPIKE_MAX_DELTA_RH) ||
                         (fabsf(data.temperature - s_prev_accepted_temp_c) > BME690_SPIKE_MAX_DELTA_C));

                    if (unconfirmed_spike) {
                        /* Re-verify immediately before calling bsec_do_steps() so a single
                         * un-CRC'd I2C bit error never corrupts the BSEC3 model. */
                        s_spike_confirm_pending = true;
                        ESP_LOGW(TAG, "Unconfirmed single-sample jump (T=%.2fC RH=%.1f%% Gas=%.0f vs prev %.0f Ohm) -> re-verifying",
                                 data.temperature, data.humidity, data.gas_resistance, s_prev_accepted_gas_ohm);
                        (void)apply_and_trigger_forced_measurement();
                    } else {
                        s_spike_confirm_pending    = false;
                        s_prev_accepted_temp_c     = data.temperature;
                        s_prev_accepted_hum_rh     = data.humidity;
                        s_prev_accepted_gas_ohm    = data.gas_resistance;
                        s_prev_accepted_htr_temp_c = s_heatr_conf.heatr_temp;
                        s_prev_accepted_htr_dur_ms = s_heatr_conf.heatr_dur;

                        (void)run_bsec_fusion(&data, esp_timer_get_time());
                    }
                } else {
                    s_bsec_nvs_fault_inhibit = true;
                    ESP_LOGE(TAG, "Sensor plausibility FAULT (mask=0x%02" PRIx32 " status=0x%02x T=%.1fC RH=%.1f%% Gas=%.0f Ohm)",
                             s_state.fault_mask, s_state.raw_status,
                             data.temperature, data.humidity, data.gas_resistance);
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
