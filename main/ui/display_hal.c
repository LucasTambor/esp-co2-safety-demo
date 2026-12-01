/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "display_hal.h"

#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "bsp/esp_sensairshuttle.h"
#include "bsp/display.h"
#include "bsp/touch.h"

static const char *TAG = "disp_hal";

#define ST7789_DRAWBUF_LINES   20U
#define ST7789_CMD_RAMCTRL_REG 0xB0U

/* CST816S raw Y range on the 1.83" 240x284 P183B001-V4-CTP panel:
 * Raw Y runs inverted from ~286 at the top edge down to ~40 at the bottom edge.
 * Map [40..286] -> [283..0] directly and keep mirror_y=false so coordinates
 * cover the full [0..BSP_LCD_V_RES - 1] logical height (including y=252..280). */
#define CST816S_RAW_Y_MIN      40
#define CST816S_RAW_Y_MAX      286

static esp_lcd_panel_handle_t s_panel_handle = NULL;
static esp_lcd_panel_io_handle_t s_io_handle = NULL;
static esp_lcd_touch_handle_t s_touch_handle = NULL;

static void touch_process_coordinates(esp_lcd_touch_handle_t tp,
                                      uint16_t *x,
                                      uint16_t *y,
                                      uint16_t *strength,
                                      uint8_t *point_num,
                                      uint8_t max_point_num)
{
    (void)tp;
    (void)strength;
    (void)max_point_num;

    const int32_t out_x_max = (int32_t)BSP_LCD_H_RES - 1;
    const int32_t out_y_max = (int32_t)BSP_LCD_V_RES - 1;

    for (uint8_t i = 0U; i < *point_num; ++i) {
        int32_t rx = (int32_t)x[i];
        int32_t ry = (int32_t)y[i];

        if (rx < 0) {
            rx = 0;
        } else if (rx > out_x_max) {
            rx = out_x_max;
        }

        int32_t mapped_y;
        if (ry <= CST816S_RAW_Y_MIN) {
            mapped_y = 0;
        } else if (ry >= CST816S_RAW_Y_MAX) {
            mapped_y = out_y_max;
        } else {
            mapped_y = ((ry - CST816S_RAW_Y_MIN) * out_y_max) /
                       (CST816S_RAW_Y_MAX - CST816S_RAW_Y_MIN);
        }

        x[i] = (uint16_t)rx;
        y[i] = (uint16_t)(out_y_max - mapped_y);
    }
}

esp_err_t display_hal_init(esp_display_present_target_config_t *out_display,
                           esp_lcd_touch_handle_t *out_touch,
                           bool *out_shared_i2c_touch)
{
    if (out_display == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(out_display, 0, sizeof(*out_display));
    if (out_touch != NULL) {
        *out_touch = NULL;
    }
    if (out_shared_i2c_touch != NULL) {
        *out_shared_i2c_touch = false;
    }

    const bsp_display_config_t bsp_disp_cfg = {
        .max_transfer_sz = (int)((BSP_LCD_H_RES * ST7789_DRAWBUF_LINES) * sizeof(uint16_t)),
    };
    ESP_RETURN_ON_ERROR(bsp_display_new(&bsp_disp_cfg, &s_panel_handle, &s_io_handle),
                        TAG, "bsp_display_new failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel_handle, true),
                        TAG, "esp_lcd_panel_disp_on_off failed");

    /* Single 240x20 internal DMA drawbuf (9,600 B) is allocated from
     * s_safe_dma_pool (.dram0.safe_ram) outside the BIST_HD_AUDIT_RAM March-A
     * span and transfers over SPI2 GDMA without runtime bounce buffers. */
    *out_display = (esp_display_present_target_config_t) {
        .hw = {
            .panel              = s_panel_handle,
            .io                 = s_io_handle,
            .panel_type         = ESP_DISPLAY_PRESENT_PANEL_IO,
            .input_pixel_format = ESP_DISPLAY_PRESENT_PIXEL_FORMAT_RGB565,
            .rotation           = ESP_DISPLAY_PRESENT_ROTATE_0,
            .swap_bytes         = (BSP_LCD_BIGENDIAN != 0),
        },
        .fb = {
            .mode               = ESP_DISPLAY_PRESENT_MODE_AUTO,
        },
        .drawbuf = {
            .lines              = ST7789_DRAWBUF_LINES,
            .buffers            = 1U,
            .in_psram           = false,
        },
    };

    if (bsp_touch_new(NULL, &s_touch_handle) == ESP_OK && s_touch_handle != NULL) {
        (void)esp_lcd_touch_set_mirror_y(s_touch_handle, false);
        s_touch_handle->config.process_coordinates = touch_process_coordinates;
        if (out_touch != NULL) {
            *out_touch = s_touch_handle;
        }
        if (out_shared_i2c_touch != NULL) {
            *out_shared_i2c_touch = true;
        }
        ESP_LOGI(TAG, "CST816S touch initialized on shared I2C0 (Q2 kept ON in sleep to protect BME690 FFI)");
    } else {
        s_touch_handle = NULL;
        ESP_LOGW(TAG, "Touch controller not detected; dashboard running in non-touch mode");
    }

    return ESP_OK;
}

void display_hal_panel_sleep(void)
{
    if (s_panel_handle != NULL) {
        (void)esp_lcd_panel_disp_on_off(s_panel_handle, false);
    }
    if (s_io_handle != NULL) {
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SLPIN, NULL, 0);
    }
}

void display_hal_rail_set(bool on)
{
    /* Active-LOW Q2 gate on GPIO5 (0 = 3.3V ON, 1 = rail OFF) */
    (void)gpio_set_level(BSP_LCD_EN, on ? 0 : 1);
}

void display_hal_send_swreset(void)
{
    if (s_io_handle != NULL) {
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SWRESET, NULL, 0);
    }
}

void display_hal_send_slpout(void)
{
    if (s_io_handle != NULL) {
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_SLPOUT, NULL, 0);
    }
}

void display_hal_finish_wake(bool needs_register_reinit)
{
    if (needs_register_reinit && s_io_handle != NULL && s_panel_handle != NULL) {
        const uint8_t madctl    = 0x00U;
        const uint8_t colmod    = 0x55U;
        const uint8_t ramctl[2] = { 0x00U, 0xF0U };
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_MADCTL, &madctl, 1);
        (void)esp_lcd_panel_io_tx_param(s_io_handle, LCD_CMD_COLMOD, &colmod, 1);
        (void)esp_lcd_panel_io_tx_param(s_io_handle, ST7789_CMD_RAMCTRL_REG, ramctl, sizeof(ramctl));
        (void)esp_lcd_panel_invert_color(s_panel_handle, true);
    }
    if (s_panel_handle != NULL) {
        (void)esp_lcd_panel_disp_on_off(s_panel_handle, true);
    }
}
