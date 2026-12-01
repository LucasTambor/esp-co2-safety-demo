# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20)
project(esp_co2_safety_pc LANGUAGES C)

if(NOT ESP_GSP_COMPONENT_DIR AND DEFINED ENV{ESP_GSP_COMPONENT_DIR})
    set(ESP_GSP_COMPONENT_DIR "$ENV{ESP_GSP_COMPONENT_DIR}")
endif()

if(NOT ESP_GSP_COMPONENT_DIR)
    foreach(candidate IN ITEMS
            "${CMAKE_CURRENT_LIST_DIR}/../managed_components/espressif__esp-gsp"
            "${CMAKE_CURRENT_LIST_DIR}/../components/espressif__esp-gsp")
        if(EXISTS "${candidate}/tools/sim_bridge/CMakeLists.txt")
            set(ESP_GSP_COMPONENT_DIR "${candidate}")
            break()
        endif()
    endforeach()
endif()

if(NOT ESP_GSP_COMPONENT_DIR)
    file(GLOB cached_gsp "$ENV{HOME}/.cache/Espressif/ComponentManager/*/espressif__esp-gsp_*")
    foreach(candidate IN LISTS cached_gsp)
        if(EXISTS "${candidate}/tools/sim_bridge/CMakeLists.txt")
            set(ESP_GSP_COMPONENT_DIR "${candidate}")
            break()
        endif()
    endforeach()
endif()

if(NOT EXISTS "${ESP_GSP_COMPONENT_DIR}/tools/sim_bridge/CMakeLists.txt")
    message(FATAL_ERROR "Install espressif/esp-gsp (idf.py reconfigure) or set ESP_GSP_COMPONENT_DIR")
endif()

add_subdirectory("${ESP_GSP_COMPONENT_DIR}/tools/sim_bridge" sim_bridge)

gsp_add_backend(esp_co2_sim
    SOURCES
        ../main/ui/ui_core.c
        ../main/ui/qrcodegen.c
        platform_pc.c
    INCLUDE_DIRECTORIES
        include
        ../main
        ../main/ui
    SCENES
        ../scenes/main.json
)
