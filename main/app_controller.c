/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "app_controller.h"
#include <string.h>
#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "ulp_lp_core.h"
#include "lp_core_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bist_hd_agent.h"
#include "bist_hd_protocol.h"
#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
#include "esp_attr.h"
#include "soc/soc.h"
#include "soc/pcr_reg.h"
#include "soc/spi_reg.h"
#include "soc/sha_reg.h"
#include "soc/aes_reg.h"
#include "modem/reg_base.h"
#include "modem/modem_syscon_reg.h"
#endif

#ifndef CONFIG_CO2_WARNING_THRESHOLD_PPM
#define CONFIG_CO2_WARNING_THRESHOLD_PPM 800
#endif
#ifndef CONFIG_CO2_ALARM_THRESHOLD_PPM
#define CONFIG_CO2_ALARM_THRESHOLD_PPM 1000
#endif
#ifndef CONFIG_CO2_HYSTERESIS_PPM
#define CONFIG_CO2_HYSTERESIS_PPM 150
#endif
#ifndef CONFIG_CO2_BUTTON_GPIO
#define CONFIG_CO2_BUTTON_GPIO 28
#endif

#define MAILBOX_TIMEOUT_MS          10000
#define INITIAL_WARMUP_LOOPS        10
#define BUTTON_DEBOUNCE_US          30000LL    /* 30 ms debounce */
#define BUTTON_LONG_PRESS_US        2500000LL  /* 2.5 s hold -> Fault Injection */

static const char *TAG = "app_ctrl";

extern const uint8_t ulp_co2_safety_bin_start[] asm("_binary_ulp_co2_safety_bin_start");
extern const uint8_t ulp_co2_safety_bin_end[]   asm("_binary_ulp_co2_safety_bin_end");

static app_telemetry_t s_tel = {0};
static app_safety_shadow_t s_shadow = {0};
static int64_t s_last_lp_rx_time_us = 0;

/* Button polling state (Active-LOW on GPIO28) */
static bool s_btn_pressed = false;
static bool s_btn_long_handled = false;
static int64_t s_btn_press_start_us = 0;
static bool s_ack_requested = false;

/*
 * Bitwise-inverted shadow redundancy helpers for .dram0.bss safety variables
 * (IEC 60730-1 Table H.1 Component 4.2 & 5.1, Clause H.2.19.4.2 / H.2.18.15, SR-11).
 */
static inline void sync_safety_shadow(void)
{
    s_shadow.state_inv                  = ~((uint32_t)s_tel.state);
    s_shadow.app_fault_mask_inv         = ~s_tel.app_fault_mask;
    s_shadow.warning_threshold_ppm_inv  = (uint16_t)~s_tel.warning_threshold_ppm;
    s_shadow.alarm_threshold_ppm_inv    = (uint16_t)~s_tel.alarm_threshold_ppm;
    s_shadow.recovery_threshold_ppm_inv = (uint16_t)~s_tel.recovery_threshold_ppm;
}

static bool verify_safety_shadow(void)
{
    if (s_shadow.state_inv                  != ~((uint32_t)s_tel.state) ||
        s_shadow.app_fault_mask_inv         != ~s_tel.app_fault_mask ||
        s_shadow.warning_threshold_ppm_inv  != (uint16_t)~s_tel.warning_threshold_ppm ||
        s_shadow.alarm_threshold_ppm_inv    != (uint16_t)~s_tel.alarm_threshold_ppm ||
        s_shadow.recovery_threshold_ppm_inv != (uint16_t)~s_tel.recovery_threshold_ppm) {
        ESP_LOGE(TAG, "SAFETY SHADOW CORRUPTION in .dram0.bss! Forcing safe state (GPIO4=LOW) and withholding checkpoints.");
        s_tel.app_fault_mask |= APP_FAULT_DATA_CORRUPTION;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        return false;
    }
    return true;
}

#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
/*
 * Full-Memory HP RAM March-A Hardware DMA Clock-Gating Wrapper ([ISS-023])
 *
 * Why this is required for safety-critical full-memory March-A on ESP32-C5:
 *  - BIST_HD_AUDIT_RAM marches the entire internal SRAM heap (_heap_start to
 *    ORIGIN(sram_seg) + LENGTH(sram_seg)) with CPU interrupts masked.
 *  - However, masking CPU interrupts (mstatus.MIE = 0) does NOT pause hardware
 *    DMA masters (Wi-Fi 6 MAC/BB DMA, BLE Baseband Link-Layer DMA, and AHB GDMA
 *    for SPI2 LCD / I2S0 Speaker / UHCI / AES / SHA), whose descriptor rings
 *    and RX/TX buffers reside in internal SRAM (_heap_start.._end).
 *  - By intercepting bist_ram_test_march_a() via -Wl,--wrap=bist_ram_test_march_a
 *    and gating the MODEM_SYSCON and PCR GDMA clock-enable bits while leaving
 *    reset bits untouched, all hardware DMA state machines freeze in place
 *    during the March-A test and resume transparently once all RAM chunks are
 *    restored.
 *  - Saved register values are stored in .dram0.safe_ram (below _heap_start)
 *    so they are never overwritten while the stack and heap are marched.
 */
extern int __real_bist_ram_test_march_a(void);

static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf1;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_fo;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_gdma_conf;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_spi2_clkm;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_i2s_tx_clkm;

/* Mask of MODEM_SYSCON_CLK_CONF_REG DMA-capable clocks to gate during March-A
 * (Data Dump, Modem Sec ECB/CCM/BAH/APB, Zigbee MAC/APB, ETM).
 * Note: BIT(30) (CLK_BLE_TIMER_EN) is intentionally kept running so the BLE
 * sleep/link timer maintains accurate time across the march window. */
#define BIST_MODEM_CLK_CONF_GATE_MASK  \
    (MODEM_SYSCON_CLK_DATA_DUMP_EN   | \
     MODEM_SYSCON_CLK_MODEM_SEC_EN   | \
     MODEM_SYSCON_CLK_MODEM_SEC_APB_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_BAH_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_CCM_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_ECB_EN | \
     MODEM_SYSCON_CLK_ZBMAC_EN       | \
     MODEM_SYSCON_CLK_ZB_APB_EN      | \
     MODEM_SYSCON_CLK_ETM_EN)

/* Mask of MODEM_SYSCON_CLK_CONF1_REG Wi-Fi 6 & BLE MAC DMA clocks.
 * Note: Only gate the MAC/APB DMA clocks (WIFIMAC, WIFI_APB, BTMAC, BT_APB) that
 * master AHB DMA transfers to HP SRAM. Do NOT gate the PHY Baseband clocks
 * (0x1FFU clk_wifibb_* or CLK_BTBB_EN) while the RF Front-End (CLK_FE_*) is active,
 * as halting WIFIBB mid-symbol desynchronizes 802.11ax CCA/TX state from the RF FE. */
#define BIST_MODEM_CLK_CONF1_GATE_MASK \
    (MODEM_SYSCON_CLK_BTMAC_EN       | \
     MODEM_SYSCON_CLK_BT_APB_EN      | \
     MODEM_SYSCON_CLK_WIFI_APB_EN    | \
     MODEM_SYSCON_CLK_WIFIMAC_EN)

IRAM_ATTR int __wrap_bist_ram_test_march_a(void)
{
    /* 0. Wait (< 1 ms) for any in-flight burst DMA transaction (SPI2 LCD,
     *    SHA-DMA, or AES-DMA) to complete before gating clocks and marching SRAM.
     *    Note 1: Do NOT wait on I2S0 PDM TX's circular GDMA ring (bsp_audio_init
     *    keeps an I2S TX GDMA channel parked=0 continuously for zero-pop audio)
     *    — I2S TX is safely frozen in place via PCR_I2S_TX_CLKM_EN below.
     *    Note 2: Check PCR_SHA_CLK_EN / PCR_AES_CLK_EN before reading SHA_BUSY_REG /
     *    AES_STATE_REG so we never read an unclocked peripheral register. */
    uint32_t hw_wait_guard = 250000U;
    while (--hw_wait_guard > 0U) {
        bool spi_busy = ((REG_READ(PCR_SPI2_CONF_REG) & PCR_SPI2_CLK_EN) != 0U) &&
                        ((REG_READ(SPI_CMD_REG(2)) & SPI_USR) != 0U);
        bool sha_busy = ((REG_READ(PCR_SHA_CONF_REG) & PCR_SHA_CLK_EN) != 0U) &&
                        (REG_READ(SHA_BUSY_REG) != 0U);
        bool aes_busy = ((REG_READ(PCR_AES_CONF_REG) & PCR_AES_CLK_EN) != 0U) &&
                        ((REG_READ(AES_STATE_REG) & AES_STATE) == 1U);
        if (!spi_busy && !sha_busy && !aes_busy) {
            break;
        }
        __asm__ volatile("nop");
    }

    /* 1. Save current peripheral & modem DMA clock-gate registers in .dram0.safe_ram */
    s_saved_pcr_gdma_conf   = REG_READ(PCR_GDMA_CONF_REG);
    s_saved_pcr_spi2_clkm   = REG_READ(PCR_SPI2_CLKM_CONF_REG);
    s_saved_pcr_i2s_tx_clkm = REG_READ(PCR_I2S_TX_CLKM_CONF_REG);
    s_saved_modem_clk_fo    = REG_READ(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG);
    s_saved_modem_clk_conf  = REG_READ(MODEM_SYSCON_CLK_CONF_REG);
    s_saved_modem_clk_conf1 = REG_READ(MODEM_SYSCON_CLK_CONF1_REG);

    /* 2. Freeze Wi-Fi 6 MAC/BB DMA, BLE MAC/BB DMA, and AHB GDMA clocks */
    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, 0U);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,
              s_saved_modem_clk_conf1 & ~BIST_MODEM_CLK_CONF1_GATE_MASK);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,
              s_saved_modem_clk_conf & ~BIST_MODEM_CLK_CONF_GATE_MASK);

    REG_WRITE(PCR_SPI2_CLKM_CONF_REG,   s_saved_pcr_spi2_clkm   & ~PCR_SPI2_CLKM_EN);
    REG_WRITE(PCR_I2S_TX_CLKM_CONF_REG, s_saved_pcr_i2s_tx_clkm & ~PCR_I2S_TX_CLKM_EN);
    REG_WRITE(PCR_GDMA_CONF_REG,        s_saved_pcr_gdma_conf   & ~PCR_GDMA_CLK_EN);

    /* Ensure all in-flight AHB/bus transactions drain before touching SRAM */
    __asm__ volatile("fence iorw, iorw\n"
                     "nop\n"
                     "nop\n"
                     "nop\n"
                     "nop\n" ::: "memory");

    /* 3. Execute full-memory HP March-A (_heap_start .. sram_seg_end) */
    int ret = __real_bist_ram_test_march_a();

    /* 4. Memory barrier + restore all peripheral & modem DMA clocks */
    __asm__ volatile("fence iorw, iorw" ::: "memory");

    REG_WRITE(PCR_GDMA_CONF_REG,        s_saved_pcr_gdma_conf);
    REG_WRITE(PCR_I2S_TX_CLKM_CONF_REG, s_saved_pcr_i2s_tx_clkm);
    REG_WRITE(PCR_SPI2_CLKM_CONF_REG,   s_saved_pcr_spi2_clkm);

    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,          s_saved_modem_clk_conf);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,         s_saved_modem_clk_conf1);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, s_saved_modem_clk_fo);

    return ret;
}
#endif /* CONFIG_ESP_BIST_HD_AUDIT_RAM */

const char *app_state_to_str(app_state_t state)
{
    switch (state) {
    case APP_STATE_INIT:         return "INIT";
    case APP_STATE_NORMAL:       return "NORMAL";
    case APP_STATE_WARNING:      return "WARNING";
    case APP_STATE_CO2_ALARM:    return "CO2_ALARM";
    case APP_STATE_PERIPH_FAULT: return "PERIPH_FAULT";
    default:                     return "UNKNOWN";
    }
}

const char *lp_link_state_to_str(lp_link_state_t link_state)
{
    switch (link_state) {
    case LP_LINK_HANDSHAKE:     return "HANDSHAKE";
    case LP_LINK_ACTIVE:        return "ACTIVE";
    case LP_LINK_CKPT_WITHHELD: return "CKPT_WITHHELD";
    case LP_LINK_TIMEOUT:       return "TIMEOUT";
    default:                    return "UNKNOWN";
    }
}

const char *iiot_cloud_state_to_str(iiot_cloud_state_t cloud_state)
{
    switch (cloud_state) {
    case IIOT_STATE_INIT:            return "INIT";
    case IIOT_STATE_PROVISIONING:    return "BLE_PROV";
    case IIOT_STATE_CLAIMING:        return "CLAIMING";
    case IIOT_STATE_WIFI_CONNECTING: return "WIFI_WAIT";
    case IIOT_STATE_CLOUD_CONNECTED: return "CLOUD_OK";
    case IIOT_STATE_DISCONNECTED:    return "OFFLINE";
    default:                         return "UNKNOWN";
    }
}

static void button_init(void)
{
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << CONFIG_CO2_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
    ESP_LOGI(TAG, "User button initialized on GPIO%d (short=Ack Alarm, hold 2.5s=Inject Hang Fault)",
             CONFIG_CO2_BUTTON_GPIO);
}

static void poll_user_button(void)
{
    int level = gpio_get_level((gpio_num_t)CONFIG_CO2_BUTTON_GPIO);
    int64_t now_us = esp_timer_get_time();

    if (level == 0) {
        if (!s_btn_pressed) {
            s_btn_pressed = true;
            s_btn_long_handled = false;
            s_btn_press_start_us = now_us;
        } else if (!s_btn_long_handled && (now_us - s_btn_press_start_us) >= BUTTON_LONG_PRESS_US) {
            s_btn_long_handled = true;
            app_controller_inject_hang_fault();
        }
    } else {
        if (s_btn_pressed) {
            int64_t held_us = now_us - s_btn_press_start_us;
            if (!s_btn_long_handled && held_us >= BUTTON_DEBOUNCE_US) {
                ESP_LOGI(TAG, "Button short press (%" PRId64 " ms) -> Acknowledging alarm latch",
                         held_us / 1000LL);
                app_controller_acknowledge_alarm();
            }
            s_btn_pressed = false;
            s_btn_long_handled = false;
        }
    }
}

static void lp_uart_init(void)
{
    lp_core_uart_cfg_t cfg = LP_CORE_UART_DEFAULT_CONFIG();

    /* See [ISS-010] in JOURNAL.md:
     * Disable LP UART default pin routing (GPIO4/GPIO5 on ESP32-C5) so
     * rtc_gpio_init() does not hijack GPIO4 (Relay) or GPIO5 (BSP_LCD_EN). */
    cfg.uart_pin_cfg.tx_io_num  = GPIO_NUM_NC;
    cfg.uart_pin_cfg.rx_io_num  = GPIO_NUM_NC;
    cfg.uart_pin_cfg.rts_io_num = GPIO_NUM_NC;
    cfg.uart_pin_cfg.cts_io_num = GPIO_NUM_NC;

    ESP_ERROR_CHECK(lp_core_uart_init(&cfg));
    ESP_LOGI(TAG, "LP UART clock/HAL initialized (GPIO4/GPIO5 preserved for HP Relay & LCD)");
}

static void lp_core_init(void)
{
    ulp_lp_core_cfg_t cfg = {
        .wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_HP_CPU,
    };

    ESP_ERROR_CHECK(ulp_lp_core_load_binary(ulp_co2_safety_bin_start,
                                            (ulp_co2_safety_bin_end - ulp_co2_safety_bin_start)));
    ESP_ERROR_CHECK(ulp_lp_core_run(&cfg));

    ESP_LOGI(TAG, "LP Safety Companion loaded and running");
}

/*
 * Decode LP_STATUS post-boot bitmask for read-only HMI telemetry and logging.
 * Note: The LP Safety Companion itself judges these bits and enters safe state
 * if any test fails; the HP application only reports them.
 */
static void record_postboot_telemetry(uint32_t mask)
{
    s_tel.lp_bist.postboot_received = true;
    s_tel.lp_bist.postboot_raw_mask = mask;
    s_tel.lp_bist.pb_cpu_reg        = (mask & BIST_HD_BIT_CPU_REG) != 0;
    s_tel.lp_bist.pb_cpu_csr        = (mask & BIST_HD_BIT_CPU_CSR) != 0;
    s_tel.lp_bist.pb_ram_march_x    = (mask & BIST_HD_BIT_RAM_X) != 0;
    s_tel.lp_bist.pb_ram_abraham    = (mask & BIST_HD_BIT_ABRAHAM) != 0;
    s_tel.lp_bist.pb_flash_crc      = (mask & BIST_HD_BIT_FLASH) != 0;
    s_tel.lp_bist.postboot_all_pass = ((mask & BIST_HD_POSTBOOT_ALL_PASS) == BIST_HD_POSTBOOT_ALL_PASS);

    ESP_LOGI(TAG, "=== Post-Boot LP BIST Telemetry (%08" PRIx32 "h) ===", mask);
    ESP_LOGI(TAG, "  CPU_REG    : %s", s_tel.lp_bist.pb_cpu_reg     ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  CPU_CSR    : %s", s_tel.lp_bist.pb_cpu_csr     ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  RAM_MARCH_X: %s", s_tel.lp_bist.pb_ram_march_x ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  RAM_ABRAHAM: %s", s_tel.lp_bist.pb_ram_abraham ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "  FLASH_CRC  : %s", s_tel.lp_bist.pb_flash_crc   ? "PASS" : "FAIL");
    ESP_LOGI(TAG, "Post-boot BIST: %s", s_tel.lp_bist.postboot_all_pass ? "PASS" : "FAIL");
}

/*
 * Decode LP_STATUS runtime bitmask for read-only HMI telemetry and logging.
 */
static void record_runtime_telemetry(uint32_t mask)
{
    s_tel.lp_bist.runtime_raw_mask = mask;
    s_tel.lp_bist.rt_cpu_reg       = (mask & BIST_HD_BIT_CPU_REG) != 0;
    s_tel.lp_bist.rt_cpu_csr       = (mask & BIST_HD_BIT_CPU_CSR) != 0;
    s_tel.lp_bist.rt_ram_march_a   = (mask & BIST_HD_BIT_RAM_A) != 0;
    s_tel.lp_bist.rt_ram_abraham   = (mask & BIST_HD_BIT_ABRAHAM) != 0;
    s_tel.lp_bist.rt_stack_canary  = (mask & BIST_HD_BIT_STACK) != 0;
    s_tel.lp_bist.runtime_all_pass = ((mask & BIST_HD_RUNTIME_ALL_PASS) == BIST_HD_RUNTIME_ALL_PASS);
}

/*
 * Read latest HP catalog audit records from the Host Diagnostic Agent (HDA)
 * for HMI display and serial logging.
 */
static void record_hp_audit_telemetry(void)
{
    bist_hd_audit_result_t cpu_audit = {0};
    bist_hd_audit_result_t csr_audit = {0};
    bist_hd_audit_result_t ram_audit = {0};

    if (bist_hd_agent_audit_get(BIST_HD_AUDIT_CPU, &cpu_audit) == 0) {
        s_tel.hp_audit.cpu_valid       = (cpu_audit.valid != 0);
        s_tel.hp_audit.cpu_pass        = (cpu_audit.valid != 0) && (cpu_audit.status == BIST_HD_STATUS_OK);
        s_tel.hp_audit.cpu_duration_ms = cpu_audit.duration_ms;
    }
    if (bist_hd_agent_audit_get(BIST_HD_AUDIT_CSR, &csr_audit) == 0) {
        s_tel.hp_audit.csr_valid       = (csr_audit.valid != 0);
        s_tel.hp_audit.csr_pass        = (csr_audit.valid != 0) && (csr_audit.status == BIST_HD_STATUS_OK);
        s_tel.hp_audit.csr_duration_ms = csr_audit.duration_ms;
    }
    if (bist_hd_agent_audit_get(BIST_HD_AUDIT_RAM, &ram_audit) == 0) {
        s_tel.hp_audit.ram_valid       = (ram_audit.valid != 0);
        s_tel.hp_audit.ram_pass        = (ram_audit.valid != 0) && (ram_audit.status == BIST_HD_STATUS_OK);
        s_tel.hp_audit.ram_duration_ms = ram_audit.duration_ms;
    }

#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
    s_tel.hp_audit.all_audits_pass = s_tel.hp_audit.cpu_pass &&
                                     s_tel.hp_audit.csr_pass &&
                                     s_tel.hp_audit.ram_pass;
#else
    s_tel.hp_audit.all_audits_pass = s_tel.hp_audit.cpu_pass &&
                                     s_tel.hp_audit.csr_pass;
#endif
    s_tel.hp_audit.qa_and_irq_ok   = (s_tel.lp_link_state == LP_LINK_ACTIVE);
}

static void emit_checkpoint(void)
{
    if (bist_hd_checkpoint_reached() == 0) {
        s_tel.ckpt_tx_count++;
    }
}

void app_controller_acknowledge_alarm(void)
{
    s_ack_requested = true;
}

esp_err_t app_controller_set_thresholds(uint16_t warning_ppm,
                                        uint16_t alarm_ppm,
                                        uint16_t *out_warn,
                                        uint16_t *out_alarm)
{
    uint16_t new_warn  = (warning_ppm != 0U) ? warning_ppm : s_tel.warning_threshold_ppm;
    uint16_t new_alarm = (alarm_ppm   != 0U) ? alarm_ppm   : s_tel.alarm_threshold_ppm;
    uint16_t hyst      = (uint16_t)CONFIG_CO2_HYSTERESIS_PPM;

    if (new_warn < 450U || new_warn > 4000U ||
        new_alarm < 600U || new_alarm > 4500U ||
        new_alarm < (uint16_t)(new_warn + hyst)) {
        ESP_LOGW(TAG, "Rejected unsafe threshold update (warn=%" PRIu16 " ppm, alarm=%" PRIu16 " ppm, min_gap=%" PRIu16 " ppm)",
                 new_warn, new_alarm, hyst);
        if (out_warn != NULL) {
            *out_warn = s_tel.warning_threshold_ppm;
        }
        if (out_alarm != NULL) {
            *out_alarm = s_tel.alarm_threshold_ppm;
        }
        return ESP_ERR_INVALID_ARG;
    }

    if (!verify_safety_shadow()) {
        return ESP_FAIL;
    }

    s_tel.warning_threshold_ppm  = new_warn;
    s_tel.alarm_threshold_ppm    = new_alarm;
    s_tel.recovery_threshold_ppm = (uint16_t)(new_alarm - hyst);
    sync_safety_shadow();

    if (out_warn != NULL) {
        *out_warn = s_tel.warning_threshold_ppm;
    }
    if (out_alarm != NULL) {
        *out_alarm = s_tel.alarm_threshold_ppm;
    }

    ESP_LOGI(TAG, "Updated eCO2 thresholds via IIoT: Warning=%" PRIu16 " ppm, Alarm=%" PRIu16 " ppm, Recovery<=%" PRIu16 " ppm",
             s_tel.warning_threshold_ppm,
             s_tel.alarm_threshold_ppm,
             s_tel.recovery_threshold_ppm);
    return ESP_OK;
}

void app_controller_inject_hang_fault(void)
{
    if (!s_tel.fault_injection_active) {
        s_tel.fault_injection_active = true;
        s_tel.app_fault_mask |= APP_FAULT_INJECTED_HANG;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        (void)relay_actuator_verify_readback(&s_tel.relay);
        ESP_LOGW(TAG, "====================================================================");
        ESP_LOGW(TAG, " FAULT INJECTION TRIGGERED: Withholding HP alive checkpoints!");
        ESP_LOGW(TAG, " Relay placed in SAFE STATE (GPIO4=LOW). LP Safety Companion will");
        ESP_LOGW(TAG, " detect checkpoint starvation and trigger an LP WDT reset (~375ms)");
        ESP_LOGW(TAG, "====================================================================");
    }
}

esp_err_t app_controller_init(app_telemetry_t *telemetry_out)
{
    uint32_t status = 0;
    int err;

    memset(&s_tel, 0, sizeof(s_tel));
    s_tel.state = APP_STATE_INIT;
    s_tel.lp_link_state = LP_LINK_HANDSHAKE;
    s_tel.warning_threshold_ppm  = (uint16_t)CONFIG_CO2_WARNING_THRESHOLD_PPM;
    s_tel.alarm_threshold_ppm    = (uint16_t)CONFIG_CO2_ALARM_THRESHOLD_PPM;
    s_tel.recovery_threshold_ppm = (uint16_t)(CONFIG_CO2_ALARM_THRESHOLD_PPM - CONFIG_CO2_HYSTERESIS_PPM);
    sync_safety_shadow();

    /* 0. Immediately place Relay Actuator in De-Energized (LOW) Safe State */
    if (relay_actuator_init() != ESP_OK) {
        s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }
    (void)relay_actuator_verify_readback(&s_tel.relay);

    button_init();

    /* 1. Boot LP Safety Companion & Start Host Diagnostic Agent (HDA) */
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_causes();
    if (cause != ESP_SLEEP_WAKEUP_ULP) {
        ESP_LOGI(TAG, "Cold boot / non-ULP wakeup (cause=%d), starting LP Safety Companion", cause);
        lp_uart_init();
        lp_core_init();
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    err = bist_hd_agent_start();
    if (err != 0) {
        ESP_LOGE(TAG, "Failed to start Host Diagnostic Agent: %d", err);
        s_tel.state = APP_STATE_PERIPH_FAULT;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Host Diagnostic Agent started (AGENT_READY sent)");

    /* 2. Wait for Post-Boot LP_STATUS from the LP Safety Companion */
    err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_POSTBOOT, MAILBOX_TIMEOUT_MS);
    if (err != 0) {
        ESP_LOGE(TAG, "Timeout waiting for LP companion post-boot status");
        s_tel.lp_link_state = LP_LINK_TIMEOUT;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }

    s_tel.lp_rx_count++;
    s_last_lp_rx_time_us = esp_timer_get_time();
    record_postboot_telemetry(status);

    /* 3. Initialize Application Peripherals (Relay Self-Test & ShuttleBoard-BME690) */
    if (relay_actuator_self_test() != ESP_OK) {
        ESP_LOGE(TAG, "Relay Digital I/O self-test failed! Keeping relay de-energized.");
        s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }

    if (co2_sensor_init() != ESP_OK) {
        ESP_LOGE(TAG, "SENSOR_FAULT: ShuttleBoard-BME690 initialization failed! Keeping relay de-energized.");
        s_tel.app_fault_mask |= APP_FAULT_SENSOR_PLAUS;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }

    /* 4. Run initial warmup loops so HDA completes its first CPU/CSR/RAM audit round */
    s_tel.lp_link_state = LP_LINK_ACTIVE;

    for (int i = 1; i <= INITIAL_WARMUP_LOOPS; i++) {
        err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
        if (err != 0) {
            ESP_LOGE(TAG, "Runtime LP_STATUS timeout on warmup loop %d", i);
            s_tel.lp_link_state = LP_LINK_TIMEOUT;
            s_tel.state = APP_STATE_PERIPH_FAULT;
            sync_safety_shadow();
            relay_actuator_force_safe_state();
            if (telemetry_out != NULL) {
                *telemetry_out = s_tel;
            }
            return ESP_FAIL;
        }

        s_tel.loop_count++;
        s_tel.lp_rx_count++;
        s_last_lp_rx_time_us = esp_timer_get_time();
        record_runtime_telemetry(status);

        bool io_ok = relay_actuator_verify_readback(&s_tel.relay);
        bool sensor_ok = (co2_sensor_service(&s_tel.sensor) == ESP_OK);

        if (!io_ok || !sensor_ok) {
            if (!io_ok) {
                s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
            }
            if (!sensor_ok) {
                s_tel.app_fault_mask |= APP_FAULT_SENSOR_PLAUS;
            }
            s_tel.state = APP_STATE_PERIPH_FAULT;
            s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
            sync_safety_shadow();
            relay_actuator_force_safe_state();
            if (telemetry_out != NULL) {
                *telemetry_out = s_tel;
            }
            return ESP_FAIL;
        }

        emit_checkpoint();
    }

    record_hp_audit_telemetry();

    /* 5. Application peripherals initialized -> Enter APP_STATE_NORMAL & Energize Relay */
    if (relay_actuator_set_energized(true) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to energize relay (readback mismatch on GPIO)! Withholding checkpoints.");
        s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        (void)relay_actuator_verify_readback(&s_tel.relay);
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }

    (void)relay_actuator_verify_readback(&s_tel.relay);
    s_tel.state = APP_STATE_NORMAL;
    sync_safety_shadow();
    ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());

    ESP_LOGI(TAG, "Application Controller initialized -> State=%s, Relay=ENERGIZED (Warning=%" PRIu16 " ppm, Alarm=%" PRIu16 " ppm, Recovery<=%" PRIu16 " ppm)",
             app_state_to_str(s_tel.state),
             s_tel.warning_threshold_ppm,
             s_tel.alarm_threshold_ppm,
             s_tel.recovery_threshold_ppm);

    if (telemetry_out != NULL) {
        *telemetry_out = s_tel;
    }
    return ESP_OK;
}

static void evaluate_co2_control_logic(void)
{
    uint16_t eco2 = s_tel.sensor.eco2_ppm;
    app_state_t prev_state = s_tel.state;

    if (s_tel.state == APP_STATE_PERIPH_FAULT) {
        relay_actuator_force_safe_state();
        return;
    }

    switch (s_tel.state) {
    case APP_STATE_NORMAL:
    case APP_STATE_WARNING:
        if (eco2 >= s_tel.alarm_threshold_ppm) {
            s_tel.state = APP_STATE_CO2_ALARM;
            s_tel.alarm_manual_latch_waiting = false;
            s_ack_requested = false;
            /* High CO2 Trip -> De-energize Fail-Safe Relay (GPIO4 = LOW) */
            if (relay_actuator_set_energized(false) != ESP_OK) {
                s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
                s_tel.state = APP_STATE_PERIPH_FAULT;
            }
            ESP_LOGW(TAG, "HIGH CO2 ALARM TRIP: eCO2=%" PRIu16 " ppm >= %" PRIu16 " ppm! Fail-safe relay DE-ENERGIZED (GPIO4=LOW)",
                     eco2, s_tel.alarm_threshold_ppm);
        } else if (eco2 >= s_tel.warning_threshold_ppm) {
            s_tel.state = APP_STATE_WARNING;
            if (prev_state != APP_STATE_WARNING) {
                ESP_LOGW(TAG, "CO2 WARNING: eCO2=%" PRIu16 " ppm >= %" PRIu16 " ppm (Relay remains ENERGIZED)",
                         eco2, s_tel.warning_threshold_ppm);
            }
        } else {
            s_tel.state = APP_STATE_NORMAL;
            if (prev_state == APP_STATE_WARNING) {
                ESP_LOGI(TAG, "CO2 returned to NORMAL: eCO2=%" PRIu16 " ppm < %" PRIu16 " ppm",
                         eco2, s_tel.warning_threshold_ppm);
            }
        }
        break;

    case APP_STATE_CO2_ALARM:
        /* Hysteresis recovery check: eCO2 must drop at or below recovery_threshold_ppm */
        if (eco2 <= s_tel.recovery_threshold_ppm) {
#if CONFIG_CO2_RELAY_MANUAL_LATCH
            if (!s_ack_requested) {
                if (!s_tel.alarm_manual_latch_waiting) {
                    s_tel.alarm_manual_latch_waiting = true;
                    ESP_LOGI(TAG, "eCO2 dropped to %" PRIu16 " ppm (<= %" PRIu16 " ppm). Press Boot button (GPIO%d) to unlatch relay.",
                             eco2, s_tel.recovery_threshold_ppm, CONFIG_CO2_BUTTON_GPIO);
                }
                break;
            }
#endif
            s_ack_requested = false;
            s_tel.alarm_manual_latch_waiting = false;

            if (relay_actuator_set_energized(true) != ESP_OK) {
                s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
                s_tel.state = APP_STATE_PERIPH_FAULT;
                relay_actuator_force_safe_state();
            } else {
                s_tel.state = (eco2 >= s_tel.warning_threshold_ppm) ? APP_STATE_WARNING : APP_STATE_NORMAL;
                ESP_LOGI(TAG, "CO2 ALARM CLEARED (eCO2=%" PRIu16 " ppm <= %" PRIu16 " ppm) -> Fail-safe relay RE-ENERGIZED (GPIO4=HIGH)",
                         eco2, s_tel.recovery_threshold_ppm);
            }
        } else {
            s_tel.alarm_manual_latch_waiting = false;
            s_ack_requested = false;
        }
        break;

    default:
        break;
    }

    sync_safety_shadow();
}

esp_err_t app_controller_step(app_telemetry_t *telemetry_out)
{
    uint32_t status = 0;

    /* Verify .dram0.bss safety state & threshold shadow integrity before control evaluation
     * (IEC 60730-1 Table H.1 Component 4.2 & 5.1, Clause H.2.19.4.2 / H.2.18.15, SR-11). */
    bool shadow_ok = verify_safety_shadow();

    poll_user_button();

    int err = bist_hd_agent_wait_lp_status(&status, BIST_HD_BIT_RUNTIME, MAILBOX_TIMEOUT_MS);
    int64_t now_us = esp_timer_get_time();

    if (err != 0) {
        s_tel.lp_link_state = LP_LINK_TIMEOUT;
        relay_actuator_force_safe_state();
        (void)relay_actuator_verify_readback(&s_tel.relay);
        if (s_last_lp_rx_time_us > 0) {
            s_tel.last_lp_msg_age_ms = (uint32_t)((now_us - s_last_lp_rx_time_us) / 1000LL);
        }
        if (telemetry_out != NULL) {
            *telemetry_out = s_tel;
        }
        return ESP_FAIL;
    }

    s_tel.loop_count++;
    s_tel.lp_rx_count++;
    s_tel.last_lp_msg_age_ms = 0;
    s_last_lp_rx_time_us = now_us;

    /* Record LP BIST and HP audit results strictly as read-only telemetry for HMI/logging.
     * The LP Safety Companion owns all BIST/audit pass/fail safe-state decisions. */
    record_runtime_telemetry(status);
    record_hp_audit_telemetry();

    /* Execute application-specific peripheral checks (BME690 + GPIO4 Readback) */
    bool sensor_ok = (co2_sensor_service(&s_tel.sensor) == ESP_OK);

    if (shadow_ok && sensor_ok && s_tel.state != APP_STATE_PERIPH_FAULT) {
        evaluate_co2_control_logic();
    }

    bool io_ok = relay_actuator_verify_readback(&s_tel.relay);

    if (!io_ok) {
        s_tel.app_fault_mask |= APP_FAULT_RELAY_READBACK;
    }
    if (!sensor_ok) {
        s_tel.app_fault_mask |= APP_FAULT_SENSOR_PLAUS;
    }
    sync_safety_shadow();

    /* Report alive checkpoint to HDA ONLY if application peripherals are plausible.
     * If a peripheral fault or injected hang occurred, de-energize GPIO4 and
     * withhold bist_hd_checkpoint_reached() so the LP Safety Companion (the supervisor)
     * detects the missed checkpoint deadline and triggers an LP WDT hardware reset. */
    if (s_tel.app_fault_mask == APP_FAULT_NONE && !s_tel.fault_injection_active) {
        s_tel.lp_link_state = LP_LINK_ACTIVE;
        emit_checkpoint();
    } else {
        s_tel.state = APP_STATE_PERIPH_FAULT;
        s_tel.lp_link_state = LP_LINK_CKPT_WITHHELD;
        sync_safety_shadow();
        relay_actuator_force_safe_state();
        (void)relay_actuator_verify_readback(&s_tel.relay);
    }

    if (telemetry_out != NULL) {
        *telemetry_out = s_tel;
    }

    return (s_tel.state != APP_STATE_PERIPH_FAULT) ? ESP_OK : ESP_FAIL;
}
