# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

set(app_sources
    "main.c"
    "relay_actuator.c"
    "co2_sensor.c"
    "app_controller.c"
    "event_log.c"
    "iiot_rainmaker.c"
    "ui_dashboard.c"
    "ui/display_hal.c"
    "ui/ui_core.c"
    "ui/qrcodegen.c"
)

idf_component_register(SRCS ${app_sources}
                       INCLUDE_DIRS "." "ui"
                       REQUIRES ulp esp-bist esp_driver_gpio esp_timer esp_pm esp_hw_support nvs_flash esp_wifi esp_event bme690 bsec i2c_bus esp_sensairshuttle esp_lcd esp_lcd_touch espressif__esp-gsp esp_rainmaker rmaker_app_network)

gsp_add_bundle(${COMPONENT_LIB})

ulp_add_project("ulp_co2_safety" "${CMAKE_CURRENT_LIST_DIR}/ulp/"
                LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}")
