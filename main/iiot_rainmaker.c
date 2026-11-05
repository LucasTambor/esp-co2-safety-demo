/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "iiot_rainmaker.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "esp_rmaker_core.h"
#include "esp_rmaker_standard_types.h"
#include "esp_rmaker_standard_params.h"
#include "esp_rmaker_standard_devices.h"
#include "esp_rmaker_standard_services.h"
#include "esp_rmaker_common_events.h"
#include "esp_rmaker_connectivity.h"
#include "esp_rmaker_work_queue.h"
#include "esp_rmaker_utils.h"
#include "app_network.h"

#ifndef CONFIG_CO2_IIOT_REPORT_PERIOD_SEC
#define CONFIG_CO2_IIOT_REPORT_PERIOD_SEC  30
#endif

static const char *TAG = "iiot_rmaker";

/* RainMaker Device & Parameter Names */
#define RMAKER_NODE_NAME        "ESP-CO2-Safety-Node"
#define RMAKER_NODE_TYPE        "IEC60730-ClassB-IIoT"
#define RMAKER_DEVICE_NAME      "CO2 Safety Monitor"

#define PARAM_SAFETY_STATE      "Safety State"
#define PARAM_ECO2_PPM          "eCO2 (ppm)"
#define PARAM_IAQ_INDEX         "IAQ Index"
#define PARAM_TEMPERATURE_C     "Temperature (C)"
#define PARAM_HUMIDITY_RH       "Humidity (%)"
#define PARAM_RELAY_ENERGIZED   "Relay Closed (Normal)"
#define PARAM_BIST_DIAG         "BIST Diagnostics"
#define PARAM_ACK_ALARM         "Acknowledge Alarm"
#define PARAM_WARN_THRESH       "Warning Threshold (ppm)"
#define PARAM_ALARM_THRESH      "Alarm Threshold (ppm)"

/* Background RainMaker + Network Startup Task Configuration:
 * Runs at low priority (2) below the supervised control loop (priority 10)
 * so CPU-intensive crypto (ECDSA/SRP6a) never starves alive checkpoints. */
#define RMAKER_NET_TASK_STACK   8192U
#define RMAKER_NET_TASK_PRIO    2U

static SemaphoreHandle_t s_iiot_mutex = NULL;
static app_iiot_telemetry_t s_iiot_info = {0};
static bool s_nvs_initialized = false;
static volatile bool s_rmaker_ready = false;
static volatile bool s_wifi_connected = false;
static int64_t s_last_wifi_retry_us = 0;

/* Interval for periodic Wi-Fi reconnect watchdog when link is down (15 s) */
#define WIFI_RECONNECT_WATCHDOG_US  (15LL * 1000000LL)

/* RainMaker Device & Parameter Handles */
static esp_rmaker_device_t *s_co2_device = NULL;
static esp_rmaker_param_t  *s_param_safety_state = NULL;
static esp_rmaker_param_t  *s_param_eco2_ppm     = NULL;
static esp_rmaker_param_t  *s_param_iaq_index    = NULL;
static esp_rmaker_param_t  *s_param_temp_c       = NULL;
static esp_rmaker_param_t  *s_param_hum_rh       = NULL;
static esp_rmaker_param_t  *s_param_relay_closed = NULL;
static esp_rmaker_param_t  *s_param_bist_diag    = NULL;
static esp_rmaker_param_t  *s_param_ack_alarm    = NULL;
static esp_rmaker_param_t  *s_param_warn_thresh  = NULL;
static esp_rmaker_param_t  *s_param_alarm_thresh = NULL;

/* Snapshot queued to the RainMaker Work Queue */
typedef struct {
    app_state_t state;
    bool alarm_manual_latch_waiting;
    bool fault_injection_active;
    bool state_changed;
    bool relay_closed;
    uint16_t eco2_ppm;
    uint16_t iaq_index;
    uint16_t warn_ppm;
    uint16_t alarm_ppm;
    float temp_c;
    float hum_rh;
    uint32_t lp_runtime_mask;
    bool lp_runtime_pass;
    bool hp_all_pass;
    bool io4_ok;
    bool sens_ok;
} rmaker_work_snapshot_t;

static rmaker_work_snapshot_t s_pending_work = {0};
static volatile bool s_work_queued = false;
static app_state_t s_last_reported_state = APP_STATE_INIT;
static bool s_last_reported_latch = false;
static int64_t s_last_report_time_us = 0;

static void parse_qr_json_fields(const char *qr_json, char *out_name, size_t name_len,
                                 char *out_pop, size_t pop_len)
{
    if (qr_json == NULL) {
        return;
    }
    const char *name_key = "\"name\":\"";
    const char *p = strstr(qr_json, name_key);
    if (p != NULL && out_name != NULL && name_len > 0) {
        p += strlen(name_key);
        const char *end = strchr(p, '"');
        if (end != NULL) {
            size_t len = (size_t)(end - p);
            if (len >= name_len) {
                len = name_len - 1U;
            }
            memcpy(out_name, p, len);
            out_name[len] = '\0';
        }
    }

    const char *pop_key = "\"pop\":\"";
    p = strstr(qr_json, pop_key);
    if (p != NULL && out_pop != NULL && pop_len > 0) {
        p += strlen(pop_key);
        const char *end = strchr(p, '"');
        if (end != NULL) {
            size_t len = (size_t)(end - p);
            if (len >= pop_len) {
                len = pop_len - 1U;
            }
            memcpy(out_pop, p, len);
            out_pop[len] = '\0';
        }
    }
}

/*
 * Unified ESP RainMaker / App Network / Wi-Fi / IP Event Handler
 * (Following official esp-rainmaker examples: switch & temperature_sensor)
 */
static void iiot_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (s_iiot_mutex == NULL) {
        return;
    }

    xSemaphoreTake(s_iiot_mutex, portMAX_DELAY);

    if (event_base == APP_NETWORK_EVENT) {
        switch (event_id) {
        case APP_NETWORK_EVENT_QR_DISPLAY:
            if (event_data != NULL) {
                snprintf(s_iiot_info.qr_payload, sizeof(s_iiot_info.qr_payload),
                         "%s", (const char *)event_data);
                parse_qr_json_fields(s_iiot_info.qr_payload,
                                     s_iiot_info.service_name, sizeof(s_iiot_info.service_name),
                                     s_iiot_info.pop, sizeof(s_iiot_info.pop));
                s_iiot_info.qr_valid = true;
                s_iiot_info.provisioned = false;
                s_iiot_info.state = IIOT_STATE_PROVISIONING;
                snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                         "SCAN QR IN RAINMAKER APP");
                ESP_LOGI(TAG, "BLE Provisioning QR ready on LCD Screen 2: %s", s_iiot_info.qr_payload);
            }
            break;
        case APP_NETWORK_EVENT_PROV_TIMEOUT:
            s_iiot_info.state = IIOT_STATE_DISCONNECTED;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "PROV TIMEOUT (REBOOT)");
            ESP_LOGW(TAG, "Provisioning timed out. Reboot or tap Reset Wi-Fi to restart provisioning.");
            break;
        case APP_NETWORK_EVENT_PROV_RESTART:
            s_iiot_info.state = IIOT_STATE_PROVISIONING;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "PROV RESTARTED - SCAN QR");
            ESP_LOGW(TAG, "Provisioning restarted due to connection failure.");
            break;
        case APP_NETWORK_EVENT_PROV_CRED_MISMATCH:
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "AUTH / POP MISMATCH");
            ESP_LOGE(TAG, "Provisioning credentials / PoP mismatch!");
            break;
        default:
            break;
        }
    } else if (event_base == RMAKER_EVENT) {
        switch (event_id) {
        case RMAKER_EVENT_INIT_DONE:
            ESP_LOGI(TAG, "RainMaker Core Initialized (Node ID: %s)", s_iiot_info.node_id);
            break;
        case RMAKER_EVENT_CLAIM_STARTED:
            s_iiot_info.state = IIOT_STATE_CLAIMING;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "ASSISTED CLAIMING...");
            ESP_LOGI(TAG, "RainMaker Assisted Claiming started");
            break;
        case RMAKER_EVENT_CLAIM_SUCCESSFUL:
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "CLAIM OK -> WIFI...");
            ESP_LOGI(TAG, "RainMaker Claiming successful");
            break;
        case RMAKER_EVENT_CLAIM_FAILED:
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "CLAIMING FAILED");
            ESP_LOGE(TAG, "RainMaker Claiming failed");
            break;
        case RMAKER_EVENT_USER_NODE_MAPPING_DONE:
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "USER MAPPING COMPLETE");
            ESP_LOGI(TAG, "RainMaker User-Node mapping completed");
            break;
        default:
            break;
        }
    } else if (event_base == RMAKER_COMMON_EVENT) {
        switch (event_id) {
        case RMAKER_MQTT_EVENT_CONNECTED:
            s_iiot_info.provisioned = true;
            s_iiot_info.state = IIOT_STATE_CLOUD_CONNECTED;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "CLOUD CONNECTED (mTLS)");
            ESP_LOGI(TAG, "Connected to ESP RainMaker Cloud MQTT Broker!");
            break;
        case RMAKER_MQTT_EVENT_DISCONNECTED:
            if (s_iiot_info.state != IIOT_STATE_PROVISIONING) {
                s_iiot_info.state = s_wifi_connected ? IIOT_STATE_DISCONNECTED : IIOT_STATE_WIFI_CONNECTING;
                snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                         s_wifi_connected ? "CLOUD RECONNECTING..." : "RECONNECTING WIFI...");
            }
            ESP_LOGW(TAG, "Disconnected from ESP RainMaker MQTT Broker (auto-reconnect active)");
            break;
        case RMAKER_EVENT_WIFI_RESET:
            s_iiot_info.provisioned = false;
            s_wifi_connected = false;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "WIFI CREDENTIALS RESET");
            ESP_LOGW(TAG, "Wi-Fi credentials reset; device will reboot into BLE Provisioning");
            break;
        case RMAKER_EVENT_FACTORY_RESET:
            s_iiot_info.provisioned = false;
            s_wifi_connected = false;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "FACTORY RESET...");
            ESP_LOGW(TAG, "Node reset to factory defaults");
            break;
        default:
            break;
        }
    } else if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            /* Disable Wi-Fi Modem Power Save (WIFI_PS_NONE) so BIST_HD_AUDIT_RAM's
             * 10 ms MODEM_SYSCON clock gating never shifts DTIM beacon wakeup timing. */
            (void)esp_wifi_set_ps(WIFI_PS_NONE);
            if (s_iiot_info.provisioned && s_iiot_info.state != IIOT_STATE_CLOUD_CONNECTED) {
                s_iiot_info.state = IIOT_STATE_WIFI_CONNECTING;
                snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                         "CONNECTING TO WIFI 6...");
            }
        } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            s_wifi_connected = false;
            s_last_wifi_retry_us = esp_timer_get_time();
            if (s_iiot_info.provisioned && s_iiot_info.state != IIOT_STATE_PROVISIONING) {
                s_iiot_info.state = IIOT_STATE_WIFI_CONNECTING;
                snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                         "RECONNECTING WIFI...");
            }
            ESP_LOGW(TAG, "Wi-Fi STA disconnected; auto-reconnect in progress...");
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        s_iiot_info.provisioned = true;
        s_wifi_connected = true;
        s_last_wifi_retry_us = esp_timer_get_time();
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
        if (s_iiot_info.state != IIOT_STATE_CLOUD_CONNECTED) {
            s_iiot_info.state = IIOT_STATE_WIFI_CONNECTING;
            snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg),
                     "WIFI OK -> CLOUD TLS...");
        }
    }

    xSemaphoreGive(s_iiot_mutex);
}

/*
 * Remote Write Callback (Runs in RainMaker MQTT / Local Control context)
 * Enforces IEC 60730 Class B Safety Boundaries:
 *  - Remote clients can NEVER directly energize GPIO4 relay.
 *  - Remote Acknowledge Alarm only requests unlatching (accepted only if eCO2 <= recovery_ppm).
 *  - Remote Warning/Alarm threshold changes are validated and clamped by app_controller_set_thresholds().
 */
static esp_err_t co2_rmaker_write_cb(const esp_rmaker_device_t *device,
                                     const esp_rmaker_param_t *param,
                                     const esp_rmaker_param_val_t val,
                                     void *priv_data,
                                     esp_rmaker_write_ctx_t *ctx)
{
    (void)device;
    (void)priv_data;

    const char *param_name = esp_rmaker_param_get_name(param);
    if (param_name == NULL) {
        return ESP_FAIL;
    }

    if (ctx != NULL) {
        ESP_LOGI(TAG, "Received remote write for '%s' via %s",
                 param_name, esp_rmaker_device_cb_src_to_str(ctx->src));
    }

    if (strcmp(param_name, PARAM_ACK_ALARM) == 0) {
        if (val.val.b) {
            ESP_LOGI(TAG, "Remote Alarm Acknowledge requested via ESP RainMaker");
            app_controller_acknowledge_alarm();
        }
        /* Always report back false so the toggle/trigger resets cleanly in the mobile app */
        esp_rmaker_param_update_and_report(param, esp_rmaker_bool(false));
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_WARN_THRESH) == 0) {
        uint16_t active_warn = 0;
        uint16_t active_alarm = 0;
        uint16_t req_warn = (val.val.i > 0) ? (uint16_t)val.val.i : 0U;
        (void)app_controller_set_thresholds(req_warn, 0U, &active_warn, &active_alarm);
        esp_rmaker_param_update_and_report(param, esp_rmaker_int((int)active_warn));
        return ESP_OK;
    }

    if (strcmp(param_name, PARAM_ALARM_THRESH) == 0) {
        uint16_t active_warn = 0;
        uint16_t active_alarm = 0;
        uint16_t req_alarm = (val.val.i > 0) ? (uint16_t)val.val.i : 0U;
        (void)app_controller_set_thresholds(0U, req_alarm, &active_warn, &active_alarm);
        esp_rmaker_param_update_and_report(param, esp_rmaker_int((int)active_alarm));
        return ESP_OK;
    }

    return ESP_OK;
}

/*
 * Work Queue Callback: Executes on the dedicated RainMaker work queue thread
 * so the 10 ms IEC 60730 supervision loop never blocks on MQTT/JSON operations.
 */
static void rmaker_report_work_fn(void *priv_data)
{
    (void)priv_data;
    if (!s_rmaker_ready || s_co2_device == NULL) {
        s_work_queued = false;
        return;
    }

    rmaker_work_snapshot_t snap;
    if (s_iiot_mutex != NULL) {
        xSemaphoreTake(s_iiot_mutex, portMAX_DELAY);
        snap = s_pending_work;
        s_work_queued = false;
        xSemaphoreGive(s_iiot_mutex);
    } else {
        snap = s_pending_work;
        s_work_queued = false;
    }

    const char *state_str = app_state_to_str(snap.state);
    if (snap.state == APP_STATE_CO2_ALARM && snap.alarm_manual_latch_waiting) {
        state_str = "ALARM_LATCHED (ACK READY)";
    } else if (snap.state == APP_STATE_PERIPH_FAULT && snap.fault_injection_active) {
        state_str = "FAULT_INJECTED_HANG";
    }

    char bist_buf[64];
    snprintf(bist_buf, sizeof(bist_buf), "LP:%08" PRIx32 "h %s | HP:%s | IO4:%s",
             snap.lp_runtime_mask,
             snap.lp_runtime_pass ? "OK" : "ERR",
             snap.hp_all_pass ? "OK" : "WAIT",
             (snap.io4_ok && snap.sens_ok) ? "OK" : "FLT");

    (void)esp_rmaker_param_update(s_param_safety_state, esp_rmaker_str(state_str));
    (void)esp_rmaker_param_update(s_param_eco2_ppm,     esp_rmaker_int((int)snap.eco2_ppm));
    (void)esp_rmaker_param_update(s_param_iaq_index,    esp_rmaker_int((int)snap.iaq_index));
    (void)esp_rmaker_param_update(s_param_temp_c,       esp_rmaker_float(snap.temp_c));
    (void)esp_rmaker_param_update(s_param_hum_rh,       esp_rmaker_float(snap.hum_rh));
    (void)esp_rmaker_param_update(s_param_relay_closed, esp_rmaker_bool(snap.relay_closed));
    (void)esp_rmaker_param_update(s_param_bist_diag,    esp_rmaker_str(bist_buf));
    (void)esp_rmaker_param_update(s_param_warn_thresh,  esp_rmaker_int((int)snap.warn_ppm));
    (void)esp_rmaker_param_update(s_param_alarm_thresh, esp_rmaker_int((int)snap.alarm_ppm));

    /* Single batched MQTT report for all updated parameters */
    (void)esp_rmaker_report_updated_params();

    /* For time-series parameters (eCO2, IAQ, Temperature), also publish their
     * time-series records once SNTP time synchronization has completed. */
    if (esp_rmaker_time_check()) {
        (void)esp_rmaker_param_update_and_report(s_param_eco2_ppm,  esp_rmaker_int((int)snap.eco2_ppm));
        (void)esp_rmaker_param_update_and_report(s_param_iaq_index, esp_rmaker_int((int)snap.iaq_index));
        (void)esp_rmaker_param_update_and_report(s_param_temp_c,    esp_rmaker_float(snap.temp_c));
    }

    /* Raise mobile push alert notification on critical state transitions */
    if (snap.state_changed) {
        char alert_msg[ESP_RMAKER_MAX_ALERT_LEN];
        if (snap.state == APP_STATE_CO2_ALARM) {
            snprintf(alert_msg, sizeof(alert_msg),
                     "SAFETY TRIP: High CO2 (%" PRIu16 " ppm >= %" PRIu16 " ppm)! Relay DE-ENERGIZED.",
                     snap.eco2_ppm, snap.alarm_ppm);
            (void)esp_rmaker_raise_alert(alert_msg);
        } else if (snap.state == APP_STATE_PERIPH_FAULT) {
            snprintf(alert_msg, sizeof(alert_msg),
                     "CRITICAL FAULT: Peripheral plausibility failure! Relay DE-ENERGIZED.");
            (void)esp_rmaker_raise_alert(alert_msg);
        } else if (snap.state == APP_STATE_WARNING) {
            snprintf(alert_msg, sizeof(alert_msg),
                     "CO2 Warning: eCO2 reached %" PRIu16 " ppm (Threshold: %" PRIu16 " ppm).",
                     snap.eco2_ppm, snap.warn_ppm);
            (void)esp_rmaker_raise_alert(alert_msg);
        }
    }
}

/*
 * Phase 1: NVS Initialization & Offline QR Pre-Computation
 * Called BEFORE app_controller_init() so NVS flash erase/init happens before
 * the LP Safety Companion arms its 50 ms LP WDT, without starting Wi-Fi/BLE yet.
 */
esp_err_t iiot_nvs_init(void)
{
    if (s_nvs_initialized) {
        return ESP_OK;
    }

    /* Silence periodic INFO-level parameter reporting logs from esp_rmaker_param;
     * only log warnings and errors from that module. */
    esp_log_level_set("esp_rmaker_param", ESP_LOG_WARN);

    s_iiot_mutex = xSemaphoreCreateMutex();
    if (s_iiot_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    memset(&s_iiot_info, 0, sizeof(s_iiot_info));
    s_iiot_info.state = IIOT_STATE_INIT;
    snprintf(s_iiot_info.status_msg, sizeof(s_iiot_info.status_msg), "STARTING RAINMAKER...");

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* Pre-populate Node ID and default BLE QR payload from base MAC address
     * so LCD Screen 2 has a valid QR code immediately at boot. */
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        snprintf(s_iiot_info.node_id, sizeof(s_iiot_info.node_id),
                 "%02X%02X%02X%02X%02X%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        snprintf(s_iiot_info.service_name, sizeof(s_iiot_info.service_name),
                 "PROV_%02x%02x%02x", mac[3], mac[4], mac[5]);
        snprintf(s_iiot_info.pop, sizeof(s_iiot_info.pop),
                 "%02x%02x%02x%02x", mac[2], mac[3], mac[4], mac[5]);
        snprintf(s_iiot_info.qr_payload, sizeof(s_iiot_info.qr_payload),
                 "{\"ver\":\"v1\",\"name\":\"%s\",\"pop\":\"%s\",\"transport\":\"ble\"}",
                 s_iiot_info.service_name, s_iiot_info.pop);
        s_iiot_info.qr_valid = true;
    }

    s_nvs_initialized = true;
    ESP_LOGI(TAG, "Phase 1 NVS initialized (Node=%s, Default BLE=%s, PoP=%s)",
             s_iiot_info.node_id, s_iiot_info.service_name, s_iiot_info.pop);
    return ESP_OK;
}

/*
 * Phase 2 Background Task:
 * Runs AFTER app_controller_init() has completed LP Post-Boot BIST, peripheral
 * self-tests, and initial warmup loops, while the main loop is actively
 * servicing checkpoints every ~25 ms.
 *
 * Performs:
 *  1. app_network_init()
 *  2. esp_event_handler_register(...)
 *  3. esp_rmaker_node_init() + Device/Param creation + Services
 *  4. esp_rmaker_start()
 *  5. app_network_start(POP_TYPE_MAC)
 */
static void rmaker_init_and_net_start_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Phase 2: Initializing Wi-Fi/BLE network stack and ESP RainMaker agent...");

    /* 1. Initialize Wi-Fi / BLE network stack (must be called before esp_rmaker_node_init) */
    app_network_init();

    /* 2. Register Event Handlers for Provisioning QR, RainMaker Claiming & MQTT Status */
    ESP_ERROR_CHECK(esp_event_handler_register(APP_NETWORK_EVENT, ESP_EVENT_ANY_ID, &iiot_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_EVENT, ESP_EVENT_ANY_ID, &iiot_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_COMMON_EVENT, ESP_EVENT_ANY_ID, &iiot_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &iiot_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &iiot_event_handler, NULL));

    /* 3. Initialize ESP RainMaker Node */
    esp_rmaker_config_t rainmaker_cfg = {
        .enable_time_sync = true,
    };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&rainmaker_cfg, RMAKER_NODE_NAME, RMAKER_NODE_TYPE);
    if (node == NULL) {
        ESP_LOGE(TAG, "Failed to initialize ESP RainMaker node");
        vTaskDelete(NULL);
        return;
    }

    const char *node_id = esp_rmaker_get_node_id();
    const char *svc_name = app_network_get_device_service_name();
    char *pop_str = app_network_get_device_pop(POP_TYPE_MAC);

    xSemaphoreTake(s_iiot_mutex, portMAX_DELAY);
    if (node_id != NULL) {
        snprintf(s_iiot_info.node_id, sizeof(s_iiot_info.node_id), "%s", node_id);
    }
    if (svc_name != NULL && pop_str != NULL) {
        snprintf(s_iiot_info.service_name, sizeof(s_iiot_info.service_name), "%s", svc_name);
        snprintf(s_iiot_info.pop, sizeof(s_iiot_info.pop), "%s", pop_str);
        snprintf(s_iiot_info.qr_payload, sizeof(s_iiot_info.qr_payload),
                 "{\"ver\":\"v1\",\"name\":\"%s\",\"pop\":\"%s\",\"transport\":\"ble\"}",
                 s_iiot_info.service_name, s_iiot_info.pop);
        s_iiot_info.qr_valid = true;
    }
    xSemaphoreGive(s_iiot_mutex);

    if (pop_str != NULL) {
        free(pop_str);
    }

    /* 4. Create Custom Industrial CO2 Safety Monitor Device & Parameters */
    s_co2_device = esp_rmaker_device_create(RMAKER_DEVICE_NAME, ESP_RMAKER_DEVICE_OTHER, NULL);
    if (s_co2_device == NULL) {
        ESP_LOGE(TAG, "Failed to create RainMaker device");
        vTaskDelete(NULL);
        return;
    }
    esp_rmaker_device_add_cb(s_co2_device, co2_rmaker_write_cb, NULL);
    esp_rmaker_device_add_param(s_co2_device,
                                esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, RMAKER_DEVICE_NAME));

    s_param_safety_state = esp_rmaker_param_create(PARAM_SAFETY_STATE, NULL,
                                                   esp_rmaker_str("NORMAL"),
                                                   PROP_FLAG_READ);
    esp_rmaker_device_add_param(s_co2_device, s_param_safety_state);
    esp_rmaker_device_assign_primary_param(s_co2_device, s_param_safety_state);

    s_param_eco2_ppm = esp_rmaker_param_create(PARAM_ECO2_PPM, NULL,
                                               esp_rmaker_int(400),
                                               PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
    esp_rmaker_device_add_param(s_co2_device, s_param_eco2_ppm);

    s_param_iaq_index = esp_rmaker_param_create(PARAM_IAQ_INDEX, NULL,
                                                esp_rmaker_int(25),
                                                PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
    esp_rmaker_device_add_param(s_co2_device, s_param_iaq_index);

    s_param_temp_c = esp_rmaker_param_create(PARAM_TEMPERATURE_C, ESP_RMAKER_PARAM_TEMPERATURE,
                                             esp_rmaker_float(25.0f),
                                             PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
    esp_rmaker_device_add_param(s_co2_device, s_param_temp_c);

    s_param_hum_rh = esp_rmaker_param_create(PARAM_HUMIDITY_RH, NULL,
                                             esp_rmaker_float(50.0f),
                                             PROP_FLAG_READ);
    esp_rmaker_device_add_param(s_co2_device, s_param_hum_rh);

    s_param_relay_closed = esp_rmaker_param_create(PARAM_RELAY_ENERGIZED, NULL,
                                                   esp_rmaker_bool(true),
                                                   PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(s_param_relay_closed, ESP_RMAKER_UI_TOGGLE);
    esp_rmaker_device_add_param(s_co2_device, s_param_relay_closed);

    s_param_bist_diag = esp_rmaker_param_create(PARAM_BIST_DIAG, NULL,
                                                esp_rmaker_str("LP:PASS | HP:PASS | IO4:OK"),
                                                PROP_FLAG_READ);
    esp_rmaker_device_add_param(s_co2_device, s_param_bist_diag);

    s_param_ack_alarm = esp_rmaker_param_create(PARAM_ACK_ALARM, ESP_RMAKER_PARAM_TOGGLE,
                                                esp_rmaker_bool(false),
                                                PROP_FLAG_READ | PROP_FLAG_WRITE);
    esp_rmaker_param_add_ui_type(s_param_ack_alarm, ESP_RMAKER_UI_TOGGLE);
    esp_rmaker_device_add_param(s_co2_device, s_param_ack_alarm);

    s_param_warn_thresh = esp_rmaker_param_create(PARAM_WARN_THRESH, NULL,
                                                  esp_rmaker_int(CONFIG_CO2_WARNING_THRESHOLD_PPM),
                                                  PROP_FLAG_READ | PROP_FLAG_WRITE | PROP_FLAG_PERSIST);
    esp_rmaker_param_add_ui_type(s_param_warn_thresh, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(s_param_warn_thresh,
                                esp_rmaker_int(500), esp_rmaker_int(4000), esp_rmaker_int(50));
    esp_rmaker_device_add_param(s_co2_device, s_param_warn_thresh);

    s_param_alarm_thresh = esp_rmaker_param_create(PARAM_ALARM_THRESH, NULL,
                                                   esp_rmaker_int(CONFIG_CO2_ALARM_THRESHOLD_PPM),
                                                   PROP_FLAG_READ | PROP_FLAG_WRITE | PROP_FLAG_PERSIST);
    esp_rmaker_param_add_ui_type(s_param_alarm_thresh, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(s_param_alarm_thresh,
                                esp_rmaker_int(650), esp_rmaker_int(4500), esp_rmaker_int(50));
    esp_rmaker_device_add_param(s_co2_device, s_param_alarm_thresh);

    ESP_ERROR_CHECK(esp_rmaker_node_add_device(node, s_co2_device));

    /* 5. Enable Standard ESP RainMaker Services (OTA, Timezone, System, Connectivity) */
    ESP_ERROR_CHECK(esp_rmaker_ota_enable_default());
    ESP_ERROR_CHECK(esp_rmaker_timezone_service_enable());

    esp_rmaker_system_serv_config_t sys_serv_cfg = {
        .flags = SYSTEM_SERV_FLAGS_ALL,
        .reboot_seconds = 2,
        .reset_seconds = 2,
        .reset_reboot_seconds = 2,
    };
    ESP_ERROR_CHECK(esp_rmaker_system_service_enable(&sys_serv_cfg));
    ESP_ERROR_CHECK(esp_rmaker_connectivity_enable());

    /* 6. Start ESP RainMaker Agent */
    ESP_LOGI(TAG, "Heap before esp_rmaker_start: internal=%u B (largest=%u B), PSRAM=%u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    ESP_ERROR_CHECK(esp_rmaker_start());

    s_rmaker_ready = true;
    ESP_LOGI(TAG, "ESP RainMaker agent started (Node=%s, BLE=%s, PoP=%s) -> Starting network...",
             s_iiot_info.node_id, s_iiot_info.service_name, s_iiot_info.pop);

    /* 7. Start BLE Provisioning or Wi-Fi Station connection (blocks until connected) */
    esp_err_t err = app_network_start(POP_TYPE_MAC);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "app_network_start failed: %s", esp_err_to_name(err));
    } else {
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "Wi-Fi network connected (WIFI_PS_NONE); RainMaker MQTT agent active");
    }

    vTaskDelete(NULL);
}

esp_err_t iiot_rainmaker_start_after_app_init(void)
{
    static bool s_started = false;
    if (!s_nvs_initialized || s_started) {
        return ESP_OK;
    }
    s_started = true;

    BaseType_t task_ok = xTaskCreate(rmaker_init_and_net_start_task,
                                     "rmaker_net",
                                     RMAKER_NET_TASK_STACK,
                                     NULL,
                                     RMAKER_NET_TASK_PRIO,
                                     NULL);
    if (task_ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rmaker_net task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void iiot_rainmaker_service(app_telemetry_t *tel)
{
    if (!s_nvs_initialized || tel == NULL || s_iiot_mutex == NULL) {
        return;
    }

    /* 1. Copy latest IIoT status & QR code payload into tel->iiot for LCD Screen 1 & Screen 2 */
    xSemaphoreTake(s_iiot_mutex, portMAX_DELAY);
    tel->iiot = s_iiot_info;
    xSemaphoreGive(s_iiot_mutex);

    if (!s_rmaker_ready) {
        return;
    }

    int64_t now_us = esp_timer_get_time();

    /* 2. Periodic Wi-Fi Reconnect Watchdog:
     *    app_wifi_internal.c calls esp_wifi_connect() on WIFI_EVENT_STA_DISCONNECTED,
     *    and esp-mqtt has auto_reconnect=true (10 s). If Wi-Fi remains disconnected
     *    for > 15 s (e.g., esp_wifi_connect() returned busy or AP was temporarily
     *    unreachable), re-trigger esp_wifi_connect(). */
    if (tel->iiot.provisioned && !s_wifi_connected &&
        tel->iiot.state != IIOT_STATE_PROVISIONING &&
        tel->iiot.state != IIOT_STATE_CLAIMING &&
        (now_us - s_last_wifi_retry_us) >= WIFI_RECONNECT_WATCHDOG_US) {
        s_last_wifi_retry_us = now_us;
        ESP_LOGW(TAG, "Wi-Fi reconnect watchdog: retrying esp_wifi_connect()...");
        (void)esp_wifi_connect();
    }

    /* 3. Check if an urgent safety state transition or periodic telemetry interval occurred */
    bool state_changed = (tel->state != s_last_reported_state) ||
                         (tel->alarm_manual_latch_waiting != s_last_reported_latch);
    bool periodic_due  = ((now_us - s_last_report_time_us) >=
                          ((int64_t)CONFIG_CO2_IIOT_REPORT_PERIOD_SEC * 1000000LL));

    if (!state_changed && (!periodic_due || !tel->sensor.has_valid_sample)) {
        return;
    }

    /* Only queue cloud reports once connected to RainMaker MQTT (or always update local param DB on state change) */
    if (!state_changed && tel->iiot.state != IIOT_STATE_CLOUD_CONNECTED) {
        return;
    }

    if (s_work_queued) {
        return;
    }

    xSemaphoreTake(s_iiot_mutex, portMAX_DELAY);
    s_pending_work.state                      = tel->state;
    s_pending_work.alarm_manual_latch_waiting = tel->alarm_manual_latch_waiting;
    s_pending_work.fault_injection_active     = tel->fault_injection_active;
    s_pending_work.state_changed              = (tel->state != s_last_reported_state);
    s_pending_work.relay_closed               = tel->relay.commanded_energized && (tel->relay.actual_pin_level == 1);
    s_pending_work.eco2_ppm                   = tel->sensor.eco2_ppm;
    s_pending_work.iaq_index                  = tel->sensor.iaq_index;
    s_pending_work.warn_ppm                   = tel->warning_threshold_ppm;
    s_pending_work.alarm_ppm                  = tel->alarm_threshold_ppm;
    s_pending_work.temp_c                     = tel->sensor.temperature_c;
    s_pending_work.hum_rh                     = tel->sensor.humidity_rh;
    s_pending_work.lp_runtime_mask            = tel->lp_bist.runtime_raw_mask;
    s_pending_work.lp_runtime_pass            = tel->lp_bist.runtime_all_pass;
    s_pending_work.hp_all_pass                = tel->hp_audit.all_audits_pass;
    s_pending_work.io4_ok                     = tel->relay.readback_ok;
    s_pending_work.sens_ok                    = tel->sensor.plausible;
    s_work_queued = true;
    xSemaphoreGive(s_iiot_mutex);

    if (esp_rmaker_work_queue_add_task(rmaker_report_work_fn, NULL) == ESP_OK) {
        s_last_reported_state = tel->state;
        s_last_reported_latch = tel->alarm_manual_latch_waiting;
        s_last_report_time_us = now_us;
    } else {
        s_work_queued = false;
    }
}

esp_err_t iiot_rainmaker_reset_wifi(void)
{
    ESP_LOGW(TAG, "Triggering Wi-Fi reset (2 s delay, then reboot into BLE Provisioning)...");
    return esp_rmaker_wifi_reset(2, 2);
}
