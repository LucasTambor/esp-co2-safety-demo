# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

set(app_sources
    "main.c"
    "relay_actuator.c"
    "co2_sensor.c"
    "app_controller.c"
    "ui_dashboard.c"
)

idf_component_register(SRCS ${app_sources}
                       INCLUDE_DIRS "."
                       REQUIRES ulp esp-bist esp_driver_gpio esp_timer bme690 i2c_bus esp_sensairshuttle
                       WHOLE_ARCHIVE)

ulp_add_project("ulp_co2_safety" "${CMAKE_CURRENT_LIST_DIR}/ulp/"
                LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}")
