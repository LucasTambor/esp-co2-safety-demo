/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ESP-SensairShuttle Display & Capacitive Touch Hardware Abstraction Layer
 * (Contract 4: Hardware & BSP ownership isolated from ESP-GSP scenes & ui_core).
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "esp_display_present_config.h"
#include "esp_lcd_touch.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the 1.83" 240x284 ST7789P3 SPI LCD and optional CST816S
 *        capacitive touch controller via ESP-SensairShuttle BSP, returning an
 *        esp_display_present target configuration backed by a single 240x20
 *        internal Safe-DMA draw stripe.
 *
 * @param out_display           Receives the presenter target configuration
 * @param out_touch             Receives the initialized CST816S handle (or NULL)
 * @param out_shared_i2c_touch  Set true when CST816S is present on shared I2C0
 * @return ESP_OK on success
 */
esp_err_t display_hal_init(esp_display_present_target_config_t *out_display,
                           esp_lcd_touch_handle_t *out_touch,
                           bool *out_shared_i2c_touch);

/**
 * @brief Put the ST7789P3 controller into DISPOFF + SLPIN low-power state.
 */
void display_hal_panel_sleep(void);

/**
 * @brief Drive the active-LOW Q2 power gate (BSP_LCD_EN / GPIO5) ON or OFF.
 */
void display_hal_rail_set(bool on);

/**
 * @brief Issue ST7789 SWRESET (0x01) during non-blocking rail wake recovery.
 */
void display_hal_send_swreset(void);

/**
 * @brief Issue ST7789 SLPOUT (0x11) during non-blocking rail wake recovery.
 */
void display_hal_send_slpout(void);

/**
 * @brief Reapply ST7789 pixel/endianness registers if required and enable DISPON.
 */
void display_hal_finish_wake(bool needs_register_reinit);

#ifdef __cplusplus
}
#endif
