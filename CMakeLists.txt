# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
# ESP-IDF v6.2 removed SOC_ADC_MAX_CHANNEL_NUM and SOC_ADC_CHANNEL_NUM(u) from
# soc_caps.h; define them (ESP32-C5 ADC1 has 6 channels) so espressif/esp_codec_dev
# (pulled in by espressif/esp_sensairshuttle) compiles cleanly.
idf_build_set_property(COMPILE_DEFINITIONS "SOC_ADC_MAX_CHANNEL_NUM=6" APPEND)
idf_build_set_property(COMPILE_DEFINITIONS "BSP_CONFIG_NO_GRAPHIC_LIB=1" APPEND)
idf_build_set_property(C_COMPILE_OPTIONS "-DSOC_ADC_CHANNEL_NUM(u)=6" APPEND)
project(esp_co2_safety_demo)
