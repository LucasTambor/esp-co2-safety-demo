# Engineering & Bug-Tracking Journal (`JOURNAL.md`)

> **Agent Instructions (Context Window Reset Recovery)**:
> 1. **Always read this file first** at the start of a new session or after a context window reset.
> 2. **Update this file in every iteration** whenever a build error, linker/Kconfig issue, runtime fault, or hardware quirk is found and fixed.
> 3. **Never auto-commit or auto-merge**: Leave all changes unstaged/uncommitted at the end of each iteration and output a conventional commit message for the user to commit and merge manually.

---

## 1. Project & Iteration Status Tracker

- **Project Path**: `/home/tambor/projects/esp-co2-safety-demo`
- **Target Hardware**: ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8`, `esp32c5`)
- **ESP-IDF Version**: `v6.2` (`/home/tambor/projects/esp-idf`)
- **Iterations**:
  - [x] **Iteration 1 (`step-1-bist-foundation`)**: Scaffold project, pull `espressif/esp-bist==2.0.0-rc.1` from ESP Component Registry, LP Safety Companion + HP Host Diagnostics Agent foundation, `README.md` (Parts 1, 3, Step 4.1) & `REQUIREMENTS.md` (`SR-1`..`SR-5`). Verified on hardware (>6,500 runtime loops passing).
  - [x] **Iteration 2 (`step-2-relay-actuator`)**: Fail-safe relay actuator on `GPIO4` (`GPIO_MODE_INPUT_OUTPUT` with pull-down + `gpio_get_level()` readback diagnostics), `README.md` (Part 2, Step 4.2, Exercise 3) & `REQUIREMENTS.md` (`SR-6`). Built cleanly with zero warnings (`esp_co2_safety_demo.bin` size `0x2c070`).
  - [x] **Iteration 3 (`step-3-bme690-sensor`)**: Add `espressif/bme690^1.1.0` from registry, ShuttleBoard-BME690 non-blocking driver (`SDA=GPIO2`, `SCL=GPIO3`, `CS=GPIO10` HIGH, `SDO=GPIO9` LOW for `0x76`) with heater/range/stuck plausibility checks and humidity-compensated eCO2 calculation, `README.md` (Step 4.3) & `REQUIREMENTS.md` (`SR-7`). Built cleanly with zero warnings (`esp_co2_safety_demo.bin` size `0x32070`).
  - [x] **Iteration 4 (`step-4-safety-supervisor`)**: Supervised QM application controller (`app_controller.c`, `app_controller.h`) exposing read-only LP/HP telemetry (`app_telemetry_t`: mailbox RX/TX counts, raw `LP_STATUS` hex masks, per-bit LP BIST flags, HP audit durations), eCO2 hysteresis control, relay cut-off, and Boot button (`GPIO28`) fault injection. Built cleanly with zero warnings (`esp_co2_safety_demo.bin`).
  - [x] **Iteration 5 (`step-5-sensairshuttle-hmi`)**: Add `espressif/esp_sensairshuttle^1.0.0` from registry, 240x284 LVGL LCD dashboard (`main/ui_dashboard.c`, `main/ui_dashboard.h` displaying live LP<->HP mailbox telemetry, per-test LP/HP BIST matrix, eCO2 & Relay state), WS2812 RGB LED indicator (`GPIO27`), and fix `[ISS-012]` LP WDT reset latch in `main/ulp/main.c`.
  - [x] **Iteration 6 (`step-6-rainmaker-iiot`)**: Add `espressif/esp_rainmaker^1.17.0` and `espressif/rmaker_app_network^1.4.5` from registry, 8 MB `partitions.csv`, `main/iiot_rainmaker.c`/`.h` with BLE Assisted Claiming + Wi-Fi 6 provisioning, mobile push alerts (`esp_rmaker_raise_alert`), safety-clamped remote control (`app_controller_set_thresholds`), and a 2-screen swipeable LVGL `lv_tileview` UI (`Screen 1`: Main Safety Dashboard; `Screen 2` on left swipe: scannable `lv_qrcode` + Provisioning/Cloud status). Built cleanly with zero warnings (`esp_co2_safety_demo.bin` size `0x262700`).
  - [x] **Low-Power Milestone 1 (`lp-m1-hmi-cleanup`)**: Remove absent WS2812 RGB LED driver (`led_indicator`, `10 MHz` RMT + `100 Hz` gamma timer) and refactor `I2S0` PDM speaker codec (`s_spk_codec` in `main/ui_dashboard.c`) to open-on-alarm / close-on-clear with scratch TX buffer protection, releasing `ESP_PM_APB_FREQ_MAX` and stopping `2.82 MHz` circular GDMA while silent (`esp_co2_safety_demo.bin` size `0x25b850`).
  - [x] **Low-Power Milestone 2 (`lp-m2-core-sensor-pm`)**: Enable FFI-safe HP Dynamic Frequency Scaling (`160 MHz` active / `48 MHz` XTAL idle, `light_sleep_enable=false`, `CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=n`, `CONFIG_PM_TICKLESS_IDLE_WAITI=y`), align `CONFIG_ULP_COPROC_RESERVE_MEM=16128` (`0x3F00`) for `.rtc.text` + PMP TOR lockdown, right-size LP/HP supervision cadence (`RUNTIME_INTERVAL_US=120000` -> `~135 ms`, `LP_WDT=250 ms`, `ckpt_loops=6` -> `~1.06 s` FTTI) with `GPIO28` `ANYEDGE` ISR capture, and add adaptive `3000 ms / 1000 ms` `BME690` sampling (`esp_co2_safety_demo.bin` size `0x262630`).
  - [x] **Low-Power Milestone 3 (`lp-m3-ffi-lcd-sleep`)**: Replace `poll_user_button()` GPIO pin polling with pure `ANYEDGE` ISR + one-shot `2.5 s` `esp_timer` + lockless `dispatch_button_events()` (`main/app_controller.c`), and replace `LV_OPA_70` fake dimming with non-blocking LCD idle sleep (`lvgl_port_stop()`, ST7789 `DISPOFF + SLPIN`, `BME690` `CHIP_ID`-verified `Q2` rail gate, `GPIO28`/alarm wake) in `main/ui_dashboard.c` and `main/co2_sensor.c` (`esp_co2_safety_demo.bin` size `0x262b20`).
  - [x] **Low-Power Milestone 4 (`lp-m4-wifi-rainmaker-pm`)**: Enable `WIFI_PS_MIN_MODEM`, `14 dBm` max TX power cap (`< 1C` on `200 mAh` cell), disconnected STA modem sleep, `3 min` BLE prov timeout, fast Wi-Fi scan, unused SoftAP/Enterprise/802.15.4/REPL pruning, single-batch delta/`180 s` RainMaker reporting (`main/iiot_rainmaker.c`), and direct `gpio_set_level(BSP_LCD_EN, ...)` `GPIO5` gate toggling without `gpio_config` conflict logs (`esp_co2_safety_demo.bin` size `0x2532c0`, `23%` free).

---

## 2. Known Issues, Root Causes & Fixes Log

### [ISS-001] `espressif/esp-bist` Pre-Release Version Resolution in `idf_component.yml`
- **Iteration**: Iteration 1
- **Symptom**: Using a wildcard or unpinned range without `pre_release: true` fails to resolve `2.0.0-rc.1` from the ESP Component Registry because `2.0.0-rc.1` is a release candidate.
- **Root Cause**: The IDF Component Manager skips pre-release versions unless explicitly pinned (`version: "==2.0.0-rc.1"`) or `pre_release: true` is specified.
- **Fix / Rule**: Pin `version: "==2.0.0-rc.1"` under `espressif/esp-bist` in `main/idf_component.yml` without `override_path`.

### [ISS-002] ULP LP-Core Linker Layout & Post-Build Flash CRC Injection
- **Iteration**: Iteration 1
- **Symptom**: Standard ULP LP-core builds fail to link `bist_esp` or fail `bist_flash_test()` at post-boot (`BIST_HD_BIT_FLASH` = 0).
- **Root Cause**:
  1. `bist_esp` requires dedicated `.safe_ram`, `.bist_ram_test_buf`, and `.bist_crc_placeholder` sections placed below `_bist_ram_test_start` so March-X/A and Abraham tests do not clobber the LP stack or mailbox state.
  2. `bist_flash_test()` compares computed `.flash.text` and `.flash.rodata` CRCs against `.bist_crc_placeholder`, which defaults to dummy values until patched post-build.
- **Fix / Rule**:
  1. Always pass `LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}"` to `ulp_add_project()` in `main/CMakeLists.txt`.
  2. Always call `bist_add_crc_postbuild(${ULP_APP_NAME})` at the end of `main/ulp/CMakeLists.txt`.

### [ISS-003] `idf.py monitor` Decodes `0x40000067` Runtime Status Mask as a ROM Address
- **Iteration**: Iteration 1 (Observed in hardware serial monitor output) -> Fixed in Iteration 2
- **Symptom**: Every time the HP application logged `mask=0x40000067`, `esp_idf_monitor` printed an extra line:
  `--- 0x40000067: __call_uart_rx_one_char_block in ROM`
- **Root Cause**: On ESP32-C5, the ROM instruction address space starts at `0x40000000`. Because `BIST_HD_BIT_RUNTIME` is `(1u << 30)` (`0x40000000`) and the passing runtime test bits (`CPU_REG | CPU_CSR | RAM_A | STACK | ABRAHAM`) equal `0x67`, the combined hex value `0x40000067` falls inside the ESP32-C5 ROM address range. `esp_idf_monitor` automatically looks up any `0x4xxxxxxx` hex string printed on UART and resolves it against the ROM ELF symbols.
- **Fix / Rule**: In Iteration 2 (`main/main.c`), changed the status bitmask format string from `0x%08" PRIx32` to `%08" PRIx32 "h` (e.g., `mask=40000067h` and `8000005bh`). This eliminates the false ROM symbol lookup in `idf.py monitor` while keeping the exact 32-bit hex mask readable.

### [ISS-004] HP RAM March-A (`BIST_HD_AUDIT_RAM`) & DMA / Interrupt Safety
- **Iteration**: Iteration 1 (Architectural constraint for Iterations 3–5)
- **Symptom**: `BIST_HD_AUDIT_RAM` takes ~10–20 ms per audit cycle on ESP32-C5 while marching live HP DRAM (`_heap_start` to end of `sram_seg`) with the FreeRTOS scheduler locked and CPU interrupts masked.
- **Root Cause**: During `bist_ram_test_march_a()`, CPU interrupts are masked while each partition is backed up to `.dram0.safe_ram`, marched, and restored. However, **DMA controllers are not paused by CPU interrupt masking**.
- **Fix / Rule (Critical for Iteration 5 LCD SPI DMA)**:
  - Any peripheral using DMA during runtime (such as the ST7789P3 SPI LCD in Iteration 5) must either allocate its LVGL draw buffers in PSRAM (`buff_spiram = true`) or ensure DMA transfers are not actively writing into internal SRAM regions covered by the HP RAM March span during `BIST_HD_AUDIT_RAM`.

### [ISS-005] `GPIO_MODE_OUTPUT` vs `GPIO_MODE_INPUT_OUTPUT` for IEC 60730 Digital I/O Readback
- **Iteration**: Iteration 2
- **Symptom**: Calling `gpio_get_level(pin)` on a pin configured with `GPIO_MODE_OUTPUT` on ESP32-C5 always returns `0`, causing readback verification to fail when the relay is energized (`HIGH`).
- **Root Cause**: On ESP32-series GPIO matrices, `GPIO_MODE_OUTPUT` disables the input pad receiver (`FUN_IE = 0`). `gpio_get_level()` reads the `GPIO_IN_REG` input register, which only reflects the physical pad voltage when `FUN_IE = 1`.
- **Fix / Rule**: Always configure safety-monitored digital outputs with `GPIO_MODE_INPUT_OUTPUT` (`main/relay_actuator.c`) and wait ~10 us (`esp_rom_delay_us(10)`) after `gpio_set_level()` before calling `gpio_get_level()` to allow the pad RC to settle.

### [ISS-006] `user-idf-tools` MCP `build_project` Missing `esp_pylib` for ESP-IDF v6.2
- **Iteration**: Iteration 2
- **Symptom**: Calling `user-idf-tools:build_project` failed with `No module named 'esp_pylib'`.
- **Root Cause**: The MCP server spawns `idf.py` without sourcing `/home/tambor/projects/esp-idf/export.sh` for the ESP-IDF v6.2 Python 3.12 virtual environment (`/home/tambor/.espressif/python_env/idf6.2_py3.12_env`).
- **Fix / Rule**: Run ESP-IDF builds via the Shell tool after sourcing `. /home/tambor/projects/esp-idf/export.sh && idf.py build`.

### [ISS-007] BME690 `140 ms` Forced-Mode Heater Duration vs `10 ms` LP Companion Checkpoint Deadline
- **Iteration**: Iteration 3
- **Symptom**: If the HP supervision task calls `bme69x_set_op_mode(BME69X_FORCED_MODE)` and blocks for `bme69x_get_meas_dur() + 100 ms` (`~140 ms`) before reading data, the LP Safety Companion (`10 ms` loop period, `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=3` = `~30 ms` deadline) detects a missed alive checkpoint (`ckpt miss`), enters `bist_hd_safe_state()`, and resets the chip via the LP WDT.
- **Root Cause**: `bist_hd_checkpoint_reached()` must be called at least once every 3 LP companion loops (`~30 ms`). Blocking the supervision task for `140 ms` starves the checkpoint counter.
- **Fix / Rule**: Implemented `co2_sensor_service()` in `main/co2_sensor.c` as a **non-blocking two-phase state machine** (`MEAS_PHASE_IDLE` -> `MEAS_PHASE_HEATING` using `esp_timer_get_time()`). Triggering `BME69X_FORCED_MODE` takes `< 0.5 ms` over I2C; intermediate `10 ms` supervision ticks return immediately while the MOX heater warms up, keeping checkpoint generation well inside the `30 ms` deadline.

### [ISS-008] BME690 First-Sample Heater Stability (`BME69X_HEAT_STAB_MSK`) After Cold Power-On
- **Iteration**: Iteration 3
- **Symptom**: On the very first 1–2 forced-mode conversions after cold power-on, the BME690 MOX hotplate may not yet set `BME69X_HEAT_STAB_MSK` (`0x10`) in `data.status`, which would trigger a false `CO2_SENSOR_FAULT_HEAT_STAB` fault lockout at startup.
- **Root Cause**: Thermal inertia of the cold MEMS hotplate on the first pulse after reset.
- **Fix / Rule**: Added a 2-sample warm-up grace counter (`s_warmup_discard_remaining = 2`) in `main/co2_sensor.c` before strictly enforcing `BME69X_HEAT_STAB_MSK | BME69X_GASM_VALID_MSK`.

### [ISS-009] Sizing `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS` for Post-Boot Peripheral Initialization
- **Iteration**: Iteration 3 (Observed on hardware in `terminals/3.txt`)
- **Symptom**:
  1. Serial monitor printed `Post-boot BIST: PASS` (`t = 849 ms`), `ShuttleBoard-BME690 initialized at I2C 0x76` (`t = 949 ms`), and `[Loop 1]`..`[Loop 4]` (`t = 949..989 ms`), then disconnected at `t = 995 ms` and repeated.
  2. Subsequent `idf.py flash` attempts failed with `ERROR: /dev/ttyACM0 failed to connect: [Errno 71] Protocol error`.
- **Root Cause**:
  1. Following IEC 60730-1 Annex H execution order, the LP Safety Companion must start and pass Post-Boot BIST (`BIST_HD_BIT_POSTBOOT`) **before** the HP application initializes its external peripherals (`relay_actuator_self_test()`, `co2_sensor_init()`, and in Iteration 5 `ui_dashboard_init()`).
  2. Once the LP companion sends `BIST_HD_BIT_POSTBOOT`, it immediately arms the `50 ms` LP WDT and enters `bist_hd_companion_loop()`, incrementing `s_checkpoint_miss_count` on every loop (`~25 ms` per loop) even before the first HP checkpoint arrives.
  3. With `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=3`, the `~80 ms` required by `co2_sensor_init()` (I2C bus init + BME690 soft-reset + 42-byte calibration read) spanned 4 companion loops before `app_main()` entered the runtime loop and emitted its first `bist_hd_checkpoint_reached()`.
  4. On Loop 4 (`t = 945 ms`), `s_checkpoint_miss_count` exceeded `3`, causing the LP companion to enter `bist_hd_safe_state()` and stop feeding the LP WDT. At `t = 995 ms`, the LP WDT reset the chip (and the internal USB-Serial/JTAG controller `/dev/ttyACM0`).
- **Fix / Rule**:
  1. **Kconfig Fix (`sdkconfig.defaults`)**: Keep LP companion startup and the `BIST_HD_BIT_POSTBOOT` gate **before** `relay_actuator_self_test()` and `co2_sensor_init()` in `main/main.c`, and increase `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=15` (`~375 ms` window) so post-boot peripheral initialization (I2C, BME690, and LCD in Iteration 5) completes well within the initial checkpoint deadline while still providing `< 400 ms` fail-closed detection if the HP main loop hangs.
  2. **Note on `sdkconfig` Regeneration**: When changing values in `sdkconfig.defaults`, delete `sdkconfig` (or run `rm -f sdkconfig && idf.py reconfigure`) so both the HP build and the `ulp_co2_safety` subproject recompile with the new `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS` value.
  3. **Hardware Recovery from LP WDT Boot-Loop**: Hold the **Boot Button (`GPIO28`)** on the ESP-SensairShuttle while unplugging and replugging the USB-C cable (or toggling the power switch) to enter ROM `DOWNLOAD(UART0/USB)` mode, then run `idf.py -p /dev/ttyACM0 flash monitor`.

### [ISS-010] `LP_CORE_UART_DEFAULT_CONFIG()` Hijacks `GPIO4` (Relay) and `GPIO5` (`BSP_LCD_EN`) into `RTC_GPIO_MODE_INPUT_ONLY`
- **Iteration**: Iteration 3 (Observed on hardware in `terminals/3.txt` after moving `relay_actuator_set_energized(true)` after Loop 10)
- **Symptom**:
  ```text
  I (1129) co2_safety: [BME690 #1] eCO2=400 ppm (IAQ=25) | T=29.32 C | RH=53.4 % | P=925.3 hPa | Gas=63618 Ohm (base=63618) | plausibility: PASS (fault=0x00)
  I (1159) co2_safety: HP Audits (CPU/CSR/RAM): PASS [CPU=PASS (0ms), CSR=PASS (0ms), RAM=PASS (10ms)]
  E (1189) relay_io: Digital I/O readback FAULT on GPIO4: commanded=1 (ENERGIZED), actual=0!
  ```
- **Root Cause**:
  1. In `esp-idf/components/ulp/lp_core/include/lp_core_uart.h`, `LP_CORE_UART_DEFAULT_CONFIG()` on `ESP32-C5` / `ESP32-C6` defines:
     - `LP_UART_DEFAULT_TX_GPIO_NUM = GPIO_NUM_5`
     - `LP_UART_DEFAULT_RX_GPIO_NUM = GPIO_NUM_4`
  2. In `app_main()`, `relay_actuator_init()` ran first (`GPIO4` configured on the HP GPIO matrix), and then `lp_uart_init()` ran `lp_core_uart_init(&cfg)` with `LP_CORE_UART_DEFAULT_CONFIG()`.
  3. `lp_core_uart_init()` called `rtc_gpio_init(GPIO_NUM_4)` and `rtc_gpio_iomux_input(GPIO_NUM_4, ...)`, which **switched `GPIO4` away from the HP GPIO matrix to the LP_IO / RTC IOMUX in `RTC_GPIO_MODE_INPUT_ONLY`!**
  4. When `relay_actuator_set_energized(true)` later called `gpio_set_level(GPIO_NUM_4, 1)` on the HP GPIO controller, the physical pad remained disconnected from the HP output driver (`actual=0`), and our IEC 60730 Digital I/O readback check (`relay_actuator_verify_readback()`) caught the exact hardware mux conflict!
  5. Additionally, `LP_UART_DEFAULT_TX_GPIO_NUM = GPIO_NUM_5` would have hijacked `GPIO5` (`BSP_LCD_EN`) in Iteration 5!
- **Fix / Rule**:
  - In `lp_uart_init()`, set `cfg.uart_pin_cfg.tx_io_num = GPIO_NUM_NC`, `rx_io_num = GPIO_NUM_NC`, `rts_io_num = GPIO_NUM_NC`, and `cts_io_num = GPIO_NUM_NC` (`-1`). `lp_uart_config_io()` skips `rtc_gpio_init()` when `pin < 0` while still initializing the LP UART peripheral clock and HAL so LP `ESP_LOG` calls do not hang, leaving `GPIO4` (Relay) and `GPIO5` (`BSP_LCD_EN`) owned exclusively by the HP GPIO controller.

### [ISS-011] Strict Domain Separation Between LP Companion, HDA, and `app_controller`
- **Iteration**: Iteration 4
- **Symptom / Architectural Smell**: Naming the HP application module `safety_supervisor` and checking `if (!runtime_all_pass || !hp_audit_pass)` on the HP core to enter a host-declared safe state conflicted with the ESP-BIST Host Diagnostics trust model (`docs/internal/host_diagnostics.rst`).
- **Root Cause**: In ESP-BIST Host Diagnostics, the **LP Safety Companion (`bist_hd_companion`)** is the sole safety supervisor and already judges all LP BIST bits, Q&A answers, HP `DIAG_RSP` audit payloads, and checkpoint deadlines to trigger `bist_hd_safe_state()`. The HP OS is QM (Quality Managed) and must only collaborate (via `bist_hd_agent`) and report status for telemetry/HMI.
- **Fix / Rule**:
  1. Renamed the HP module to `app_controller` (`main/app_controller.c`, `main/app_controller.h`), representing the **Supervised QM Application**.
  2. `app_controller` treats `bist_hd_agent_wait_lp_status()` and `bist_hd_agent_audit_get()` strictly as **read-only telemetry** (`record_postboot_telemetry`, `record_runtime_telemetry`, `record_hp_audit_telemetry`) for serial logging and the Iteration 5 LCD HMI.
  3. `app_controller` only evaluates application-owned peripheral checks (`co2_sensor_service()` and `relay_actuator_verify_readback()`). When a peripheral fault or injected hang occurs, `app_controller` de-energizes `GPIO4` (`LOW`) and **withholds `bist_hd_checkpoint_reached()`** (`LP_LINK_CKPT_WITHHELD`) so the LP Safety Companion (the true supervisor) detects the missed checkpoint deadline and resets the chip via the LP WDT.

### [ISS-012] Custom `bist_hd_safe_state()` Override in `main/ulp/main.c` Prevented `s_in_safe_state` From Latching (LP WDT Kept Being Fed!)
- **Iteration**: Iteration 4 / Fixed in Iteration 5 (Observed in `terminals/3.txt` lines 35–69)
- **Symptom**: After holding `GPIO28` to trigger Fault Injection (`MBX=CKPT_WITHHELD`), `RX` continued incrementing past `15` loops (`RX=2044`..`2054+`, `CKPT=2042`) without the LP WDT resetting the board!
- **Root Cause**:
  1. In `managed_components/espressif__esp-bist/src/bist/companion/bist_hd_companion.c`, `s_in_safe_state` is a `static bool` variable private to `bist_hd_companion.c`.
  2. The library's default `__attribute__((weak)) void bist_hd_safe_state(void)` sets `s_in_safe_state = true;`. At the top of `bist_hd_companion_loop()`, `if (s_in_safe_state) { return 0; }` skips `lp_wdt_feed()`.
  3. Because `main/ulp/main.c` defined a strong override of `bist_hd_safe_state()`, the library's weak `bist_hd_safe_state()` was **replaced** and `s_in_safe_state` in `bist_hd_companion.c` was **never set to `true`**!
  4. Furthermore, in `main/ulp/main.c`, `bist_hd_Safe_state()` called `bist_hd_comp_port_send(&notify)` which uses `MAILBOX_SEND_WAIT (-1)`. Or when `bist_hd_companion_loop()` was called again, `s_in_safe_state` was still `0`, so it kept calling `lp_wdt_feed()`!
- **Fix / Rule**:
  - Removed the custom `bist_hd_safe_state()` override from `main/ulp/main.c` (making `main/ulp/main.c` identical to `samples/idf/main/ulp/main.c` and `tests/integration/hd_idf/main/ulp/main.c`). Now, when `s_checkpoint_miss_count > CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS`, the library's `bist_hd_safe_state()` sets `s_in_safe_state = true`, subsequent `bist_hd_companion_loop()` calls return immediately without calling `lp_wdt_feed()`, and the LP WDT resets the SoC 50 ms later.

### [ISS-013] Sharing `I2C_NUM_0` Cleanly Between CST816S Touch (`bsp_touch_new`) and BME690 (`i2c_bus_v2`)
- **Iteration**: Iteration 5 / Updated in Iteration 6
- **Symptom / Risk**: `bsp_touch_new()` calls `bsp_i2c_init()` on `I2C_NUM_0` (`GPIO2`/`GPIO3`) using `i2c_new_master_bus()`, whereas `espressif/bme690` uses `i2c_bus_create(I2C_NUM_0, &conf)`.
- **Root Cause & Resolution**:
  1. In `espressif/i2c_bus` v1.5.2 (`i2c_bus_v2.c` lines 104–115), `i2c_bus_create()` first checks `if (i2c_master_get_bus_handle(port, &s_i2c_bus[port].bus_handle) == ESP_OK)` and automatically reuses the existing `I2C_NUM_0` master bus handle created by `bsp_i2c_init()`!
  2. Therefore, calling `ui_dashboard_init()` (which calls `bsp_touch_new()` for the CST816S touch controller at `0x15` so the user can swipe left/right between Screen 1 and the Screen 2 RainMaker QR code) **before** `co2_sensor_init()` (`0x76`) allows both devices to share `I2C_NUM_0` seamlessly without any driver conflict.
  3. LVGL draw buffers remain allocated in PSRAM (`buff_spiram = true`) to satisfy `[ISS-004]`.

### [ISS-014] `espressif/esp_sensairshuttle` v1.0.0 (`bsp_audio.c`) & `espressif/esp_codec_dev` v1.5.11 Compatibility on ESP-IDF v6.2
- **Iteration**: Iteration 5
- **Symptom**:
  1. `src/bsp_audio.c` in `espressif/esp_sensairshuttle` failed to compile because `audio_codec_adc_cfg_t` in `espressif/esp_codec_dev` is guarded by `CONFIG_CODEC_DATA_ADC_SUPPORT` and `dummy_codec_new()` is guarded by `CONFIG_CODEC_DUMMY_SUPPORT` (both default to `n`).
  2. Once enabled, `platform/audio_codec_data_adc.c` in `espressif/esp_codec_dev` failed on ESP-IDF v6.2 because `SOC_ADC_MAX_CHANNEL_NUM` and `SOC_ADC_CHANNEL_NUM(unit)` were removed from ESP-IDF v6.2's `soc_caps.h`.
- **Fix / Rule**:
  1. Enabled `CONFIG_CODEC_DUMMY_SUPPORT=y` and `CONFIG_CODEC_DATA_ADC_SUPPORT=y` in `sdkconfig.defaults`.
  2. Added `idf_build_set_property(COMPILE_DEFINITIONS "SOC_ADC_MAX_CHANNEL_NUM=6" APPEND)` and `idf_build_set_property(C_COMPILE_OPTIONS "-DSOC_ADC_CHANNEL_NUM(u)=6" APPEND)` in the top-level `CMakeLists.txt` (ESP32-C5 `ADC1` has 6 channels).

### [ISS-015] Cold-Start BME690 MOX Resistance (`~2.5 MOhm`) Poisoning Clean-Air Baseline (`eCO2 = 3792 ppm` in Clean Air)
- **Iteration**: Post-Iteration 5 Refinement (Observed in `terminals/3.txt` lines 9974–10025)
- **Symptom**: Immediately after boot in normal room air, Sample #2 reported `eCO2=3792 ppm ... Gas=52405 Ohm (base=2505350)` and tripped `CO2_ALARM`.
- **Root Cause**:
  1. On the first forced-mode pulse after `bme69x_soft_reset()`, the MOX hotplate is still cold, so `data.gas_resistance` reads `~2.5 MOhm` (`2,505,350 Ohm`).
  2. Although `s_warmup_discard_remaining` masked the `HEAT_STAB` fault bit during warmup, `co2_sensor_service()` still passed that unheated `2.5 MOhm` sample into `compute_eco2_and_iaq()`, which seeded `gas_baseline_ohm = 2,505,350 Ohm`!
  3. On Sample #2, once the hotplate reached `320 C`, the true clean-air resistance was `~52–83 kOhm`. Because `gas_baseline_ohm` was poisoned at `2.5 MOhm`, `ratio = 52,405 / 2,505,350 = 0.02` (clamped to `0.05`), producing a false `3792 ppm` reading.
- **Fix / Rule**:
  1. In `co2_sensor_service()` (`main/co2_sensor.c`), completely skip `compute_eco2_and_iaq()` while `s_warmup_discard_remaining > 0` (`BME690_WARMUP_DISCARD_PULSES = 3` at a fast `180 ms` warmup interval), keeping `eco2_ppm = 400` and `gas_baseline_ohm = 0` until the hotplate has completed 3 full `320 C` heating pulses.
  2. Seed `gas_baseline_ohm` and `s_ref_hum_rh` only on the first post-warmup thermally-stabilized sample (`~55–85 kOhm`), and compute humidity compensation relative to `s_ref_hum_rh` (`hum_rh - s_ref_hum_rh`) with a 4% clean-air deadband (`ratio >= 0.96 -> 400 ppm`).

### [ISS-016] Dedicated FreeRTOS Task & `esp_codec_dev` Initialization Order for Clean `bsp_audio` Speaker Tone
- **Iteration**: Post-Iteration 5 Refinement
- **Symptom**: Calling `esp_codec_dev_write()` once every `200 ms` from the main loop produced a clicking/stuttering sound (or silence when `esp_codec_dev_set_out_vol(100)` was called before `esp_codec_dev_open()`).
- **Root Cause**:
  1. In `esp_codec_dev.c`, `esp_codec_dev_set_out_vol()` checks `_verify_codec_setting()`, which fails unless `esp_codec_dev_open()` has already been called! If `set_out_vol(100)` is called before `open()`, `dev->volume` remains `0` (`-96 dB` mute) when `_update_codec_setting()` runs at the end of `esp_codec_dev_open()`.
  2. Writing a single short buffer from the main loop starves the I2S PDM TX DMA ring buffer between writes (`auto_clear = true`), causing clicks instead of a continuous tone.
- **Fix / Rule**:
  1. Call `esp_codec_dev_open(s_spk_codec, &fs)` (`44100 Hz`, `16-bit`, `channel = 1`) **first**, and then call `esp_codec_dev_set_out_vol(s_spk_codec, 100)` (`0 dB` unity gain).
  2. Spawn a dedicated FreeRTOS task (`buzzer_audio_task`, priority 4) that blocks indefinitely on `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` (0% CPU overhead when idle, avoiding MISRA-C Dir 4.12 heap churn and `_i2s_lock` mutex leaks that `vTaskDelete()` would cause) and wakes via `xTaskNotifyGive()` on alarm/fault entry to stream back-to-back `1024`-sample (`~23.2 ms`) `2.45 kHz` PCM chunks (`8` chunks = `~185 ms` ON for `CO2_ALARM`, `4` chunks = `~93 ms` ON for `PERIPH_FAULT`), flushing two silent chunks to zero the DMA descriptors cleanly between beeps.

### [ISS-017] ESP RainMaker `app_network_start()` Blocking Behavior & PSRAM TLS Allocation for `BIST_HD_AUDIT_RAM`
- **Iteration**: Iteration 6
- **Symptom / Risk**:
  1. In `espressif/rmaker_app_network`, `app_network_start()` blocks internally on `xEventGroupWaitBits(network_event_group, NETWORK_CONNECTED_EVENT, false, true, portMAX_DELAY)` until BLE provisioning and Wi-Fi connection complete. Calling it synchronously on `app_main()` would stall the `10 ms` IEC 60730 supervision loop or prevent the LCD UI from updating while waiting for the user to scan the QR code.
  2. Wi-Fi, NimBLE, and mbedTLS allocate significant heap memory during TLS handshakes, which if placed in internal SRAM would increase the duration of `BIST_HD_AUDIT_RAM` (where CPU interrupts are masked during March-A) and risk exceeding the `5 ms` `IRQ_LATENCY` budget.
- **Fix / Rule**:
  1. Call `iiot_rainmaker_init()` **before** `app_controller_init()` (so NVS and radio init happen before the LP Safety Companion arms its `50 ms` LP WDT), and spawn `app_network_start(POP_TYPE_MAC)` in a dedicated background task (`rmaker_net_start_task`).
  2. Enable `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y` and `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y` in `sdkconfig.defaults` so Wi-Fi/LWIP and mbedTLS buffers are allocated in the 8 MB PSRAM outside internal SRAM.
  3. Offload all runtime parameter updates (`esp_rmaker_param_update` + `esp_rmaker_report_updated_params`) and mobile push alerts (`esp_rmaker_raise_alert`) to the RainMaker work queue via `esp_rmaker_work_queue_add_task()`.

### [ISS-018] `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384` Exhausting Internal SRAM Before `esp_rmaker_work_queue_start()`
- **Iteration**: Iteration 6 (Observed on hardware in `terminals/3.txt` lines 6213–6245)
- **Symptom**:
  ```text
  I (2326) heap_init: Initializing. RAM available for dynamic allocation:
  I (2332) heap_init: At 4083EA20 len 0001DB80 (118 KiB): RAM
  ...
  I (2433) esp_psram: Reserving pool of 32K of internal memory for DMA/internal allocations
  ...
  I (3713) esp_rmaker_core: Starting RainMaker Work Queue task
  E (3713) esp_rmaker_work_queue: Couldn't create RainMaker work queue task
  ESP_ERROR_CHECK failed: esp_err_t 0xffffffff (ESP_FAIL) at iiot_rainmaker.c:567 (esp_rmaker_start())
  ```
- **Root Cause**:
  1. With Wi-Fi 6, NimBLE, LVGL, and ESP-BIST enabled on `ESP32-C5`, the remaining internal SRAM heap at boot is `~129 KiB`.
  2. Setting `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384` (16 KB) caused **every `malloc()` smaller than 16 KB** (all LVGL widget structures, NVS caches, RainMaker node/param strings, and Wi-Fi structures) to be allocated from internal SRAM instead of the 8 MB PSRAM!
  3. Simultaneously, `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=32768` locked away 32 KB of internal SRAM for explicit `MALLOC_CAP_DMA` allocations, and `CONFIG_ESP_WIFI_STATIC_TX_BUFFER=y` + `CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM=16` consumed `> 50 KB` of internal SRAM during `app_network_init()`.
  4. By the time `esp_rmaker_start()` called `xTaskCreate()` for `rmaker_queue_task` (which requires a contiguous `5120`-byte internal SRAM stack block), internal SRAM had no contiguous `5120`-byte block left.
- **Fix / Rule**:
  1. Set `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=256` and `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=8192` in `sdkconfig.defaults` so general `malloc()` calls `> 256` bytes go directly into the 8 MB PSRAM while keeping internal SRAM free for FreeRTOS task stacks (`xTaskCreate`) and DMA descriptors.
### [ISS-019] Two-Phase NVS vs. RainMaker/Network Initialization & Hardware DMA Coexistence with Wi-Fi 6 / BLE
- **Iteration**: Iteration 6 (Observed on hardware in `terminals/3.txt` lines 6900–7309)
- **Symptom**:
  ```text
  I (4054) app_ctrl: Application Controller initialized -> State=NORMAL, Relay=ENERGIZED
  I (4064) iiot_rmaker: Starting RainMaker network provisioning / Wi-Fi connection task...
  I (4064) app_network: Reusing cached sec2 salt-verifier from NVS
  I (4074) network_prov_scheme_ble: BT memory released
  I (4084) app_wifi: Starting provisioning
  I (4084) phy_init: phy_version 109,edb400d6,Mar 10 2026,10:22:11
  ```
  (System halted as soon as `app_network_start()` enabled the BLE/Wi-Fi PHY).
- **Root Cause**:
  1. **NVS vs. RainMaker/Network Startup Ordering**: `nvs_flash_init()` should run early in Phase 1 (`iiot_nvs_init()`), whereas `app_network_init()`, `esp_rmaker_node_init()`, `esp_rmaker_start()`, and `app_network_start()` should all run in Phase 2 (`iiot_rainmaker_start_after_app_init()`) only **after** `app_controller_init()` has completed the LP Post-Boot BIST handshake, peripheral self-tests, and initial warmup loops.
  2. **Wi-Fi 6 / BLE Baseband DMA vs. `BIST_HD_AUDIT_RAM` (`[ISS-004]`)**: Once `esp_bt_controller_enable()` or `esp_wifi_start()` activates the radio on `ESP32-C5`, the Wi-Fi MAC and BLE baseband DMA engines continuously read/write internal SRAM TX/RX buffers (`MALLOC_CAP_DMA` in `_heap_start.._end`) even when CPU interrupts are masked! When `BIST_HD_AUDIT_RAM` marched `_heap_start.._end` (writing `0x00000000` and `0xFFFFFFFF` over live internal SRAM chunks), the active BLE/Wi-Fi baseband DMA either read `0xFFFFFFFF` as a descriptor pointer (bus fault) or wrote into the marched chunk mid-test (causing `bist_ram_test_march_a()` to fail and the LP Companion to enter `bist_hd_safe_state()`).
  3. **RF Calibration Critical Sections vs. `5 ms` Q&A Budget**: During `register_chipv7_phy()`, RF calibration briefly disables interrupts for `> 5 ms`, which exceeds a `5000 us` Q&A IRQ latency budget.
- **Fix / Rule**:
  1. Split `main/iiot_rainmaker.c` into **Phase 1 (`iiot_nvs_init()`)** before `app_controller_init()` and **Phase 2 (`iiot_rainmaker_start_after_app_init()`)** after `app_controller_init()`.
  2. Disabled `CONFIG_ESP_BIST_HD_AUDIT_RAM=n` on the HP radio host when Wi-Fi 6 / BLE DMA is active (while keeping full LP SRAM March-X/A + Abraham and HP `BIST_HD_AUDIT_CPU` + `BIST_HD_AUDIT_CSR` active) and widened `CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US=50000` / `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US=25000` to accommodate RF PHY calibration critical sections.

### [ISS-020] Single-Core Priority Inversion (`rmaker_net` vs `main_task`) & SPI GDMA Bounce Buffer Exhaustion (`spicommon_dma_setup_priv_buffer`)
- **Iteration**: Iteration 6 (Observed on hardware in `terminals/3.txt` lines 7640–7657)
- **Symptom**:
  ```text
  I (3924) esp_claim: Initialising Assisted Claiming. This may take time.
  I (3924) co2_sensor: BME690 heater warm-up pulse (2 remaining): T=56.37C RH=11.7% Gas=59452 Ohm (status=0xa0)
  E (4014) spi_common: spicommon_dma_setup_priv_buffer(481): Failed to allocate priv TX buffer
  E (4014) lcd_panel.io.spi: panel_io_spi_tx_color(406): spi transmit (queue) color failed
  E (4014) lcd_panel.st7789: panel_st7789_draw_bitmap(229): io tx color failed
  ```
  Followed by an LP WDT reset (`Done` in `idf.py monitor`).
- **Root Cause**:
  1. **Single-Core Priority Inversion Starving `main_task` Checkpoints**: On the single-core `ESP32-C5`, `app_main()` (`main_task`) defaults to FreeRTOS **priority 1**, whereas `rmaker_net` was spawned at **priority 5** and `LVGL` runs at **priority 4**. When `rmaker_net` executed CPU-bound Assisted Claiming ECDSA / SRP6a math without yielding for `> 375 ms`, it completely preempted `main_task` (priority 1), starving `bist_hd_checkpoint_reached()` and causing the LP Safety Companion to trigger an LP WDT reset!
  2. **SPI GDMA PSRAM Bounce Buffer Failure (`spicommon_dma_setup_priv_buffer`)**: On `ESP32-C5`, SPI GDMA cannot DMA directly from external PSRAM (`buff_spiram = true`). On every LVGL flush, `spi_master` called `spicommon_dma_setup_priv_buffer()` to dynamically `heap_caps_malloc(19200, MALLOC_CAP_DMA)` in internal SRAM. Once Wi-Fi had allocated its internal SRAM buffers, a contiguous `19.2 KB` internal DMA bounce buffer was unavailable, causing `panel_io_spi_tx_color` to fail!
- **Fix / Rule**:
  1. Elevate `app_main()` to **priority 10** (`vTaskPrioritySet(NULL, 10)`) and lower `RMAKER_NET_TASK_PRIO` to **priority 2** (with `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=40` = `~1.0 s`). Because `app_controller_step()` blocks on `bist_hd_agent_wait_lp_status()` for `~25 ms` per loop and runs for `< 0.2 ms`, priority 10 guarantees deterministic checkpointing while giving `> 99%` of CPU time to `rmaker_net` and `LVGL`.
  2. Allocate the LVGL draw buffer once at startup in internal DMA-capable SRAM (`buff_dma = true`, `buff_spiram = false`, `buffer_size = BSP_LCD_H_RES * 20` = `9,600` bytes) so `spi_master` DMAs directly from the static buffer with zero runtime bounce-buffer `malloc()`/`free()` calls.
  3. **Critical `.dram0.bss` Discovery (`work_mem_int`, `64 KB`)**: By default, LVGL v9 sets `CONFIG_LV_USE_BUILTIN_MALLOC=y`, which declares `static MEM_UNIT work_mem_int[65536 / 8]` in `.dram0.bss`—consuming **64 KB of internal SRAM** before `main()` even starts and leaving only `14.8 KB` of internal SRAM for `r_ble_controller_init()` (`BT_OSI_MEM: alloc failed`, `ble ll env init error code:-13`)! Setting `CONFIG_LV_USE_CLIB_MALLOC=y`, `CONFIG_LV_USE_CLIB_STRING=y`, and `CONFIG_LV_USE_CLIB_SPRINTF=y` in `sdkconfig.defaults` eliminates the 64 KB `work_mem_int` array from `.dram0.bss`, routing LVGL widget allocations into the 8 MB PSRAM and freeing **+65,536 bytes of internal DMA SRAM** for the BLE and Wi-Fi 6 controllers!

### [ISS-021] Protocomm Security Version 2 (SRP6a) vs. Security Version 1 (X25519 + PoP) in ESP RainMaker Mobile App
- **Iteration**: Iteration 6 (Observed on hardware in `terminals/3.txt` lines 9891–9897)
- **Symptom**:
  ```text
  E (16973) srp6a: esp_srp_exchange_proofs(836): Failed to validate user proof
  E (16973) security2: Failed to authenticate client proof!
  E (16973) security2: Session setup error -1
  E (16973) protocomm_nimble: Invalid content received, killing connection
  E (16983) app_network: Received incorrect PoP or invalid security params! event: 2
  ```
- **Root Cause**:
  1. `espressif/rmaker_app_network` v1.4.5 recently changed its Kconfig default from `CONFIG_APP_PROV_SECURITY_VERSION_1` (X25519 + AES-CTR + PoP) to `CONFIG_APP_PROV_SECURITY_VERSION_2` (SRP6a username + verifier).
  2. Additionally, on the first boot before `erase-flash`, the `fctry` partition (`0x620000`) contained uninitialized flash bytes, which `read_random_bytes_from_nvs()` / `read_sec2_blob_from_nvs()` cached as a stale `sec2_salt` / `sec2_verifier` pair (`app_network: Reusing cached sec2 salt-verifier from NVS`) that did not match the MAC-derived PoP (`13e24cdc`) or standard RainMaker mobile app Sec1 handshake.
- **Fix / Rule**:
  1. Explicitly set `CONFIG_APP_PROV_SECURITY_VERSION_1=y` in `sdkconfig.defaults` so BLE provisioning uses the standard ESP RainMaker Security Version 1 (X25519 + PoP `13e24cdc`) with QR format `{"ver":"v1","name":"PROV_xxxxxx","pop":"xxxxxxxx","transport":"ble"}` supported by all iOS and Android ESP RainMaker app versions without NVS `sec2_verifier` caching issues.

### [ISS-022] `esp_rmaker_param: Current time not yet available. Cannot report time series data.` at Initial MQTT Connect
- **Iteration**: Iteration 6 (Observed on hardware in `terminals/3.txt` lines 97–108)
- **Symptom**:
  ```text
  I (23343) esp_rmaker_param: Reporting params (init): ...
  E (23393) esp_rmaker_param: Current time not yet available. Cannot report time series data.
  ...
  I (38743) esp_rmaker_time: SNTP Synchronised.
  ```
- **Root Cause**:
  1. In `managed_components/espressif__esp_rainmaker/src/core/esp_rmaker_core.c` (lines 700–704):
     ```c
     if (esp_rmaker_priv_data->enable_time_sync) {
     #ifdef CONFIG_MBEDTLS_HAVE_TIME_DATE
         esp_rmaker_time_wait_for_sync(portMAX_DELAY);
     #endif
     }
     ```
     Because `CONFIG_MBEDTLS_HAVE_TIME_DATE` is disabled by default in ESP-IDF, `esp_rmaker_core` did **not** wait for `esp_rmaker_time_wait_for_sync()` after getting an IP address (`t = 21.2 s`) before connecting to MQTT (`t = 23.3 s`).
  2. When `esp_rmaker_params_mqtt_init()` ran at `t = 23.3 s`, it called `esp_rmaker_report_all_ts_params()` for our three `PROP_FLAG_TIME_SERIES` parameters (`eCO2`, `IAQ`, `Temperature`), while SNTP only finished synchronizing at `t = 38.7 s` (`esp_rmaker_time_check() == false` at `t = 23.3 s`).
- **Fix / Rule**:
  1. Enable `CONFIG_MBEDTLS_HAVE_TIME_DATE=y` in `sdkconfig.defaults` so `esp_rmaker_core` automatically calls `esp_rmaker_time_wait_for_sync()` right after `IP_EVENT_STA_GOT_IP` and before initializing MQTT parameters (and also validates X.509 certificate expiration dates over TLS).
  2. In `rmaker_report_work_fn()` (`main/iiot_rainmaker.c`), check `if (esp_rmaker_time_check())` and call `esp_rmaker_param_update_and_report()` for the time-series parameters (`eCO2`, `IAQ`, `Temperature`) so historical time-series data points are published on every periodic cycle once SNTP is synchronized.

### [ISS-023] Full-Memory `CONFIG_ESP_BIST_HD_AUDIT_RAM=y` Alongside Active Wi-Fi 6, BLE & SPI GDMA via Hardware DMA Clock Gating
- **Iteration**: Iteration 6
- **Symptom / Requirement**:
  - For an IEC 60730 Class B safety-critical product, disabling `CONFIG_ESP_BIST_HD_AUDIT_RAM` or testing only a small subset of HP SRAM is not acceptable: the entire HP DRAM span (`_heap_start` through `ORIGIN(sram_seg) + LENGTH(sram_seg)`) must be tested by `bist_ram_test_march_a()`.
  - However, when Wi-Fi 6, BLE, SPI2 LCD, and I2S0 Audio are active on `ESP32-C5`, their hardware DMA controllers continuously access descriptor rings and buffers in `_heap_start..sram_seg_end` even when CPU interrupts are masked (`mstatus.MIE = 0`).
- **Root Cause**:
  - In `espressif/esp-bist` (`src/bist/host/bist_hd_audits.c`), `BIST_HD_AUDIT_RAM` calls `bist_hd_platform_preempt_lock()` and `bist_hd_platform_irq_lock()`, which only stops the CPU scheduler and CPU ISRs—not hardware bus masters (`MODEM_SYSCON` Wi-Fi/BLE MAC & Baseband DMA and `PCR` AHB GDMA).
- **Fix / Rule**:
  1. Intercept `bist_ram_test_march_a()` on the HP core using `-Wl,--wrap=bist_ram_test_march_a` in `main/CMakeLists.txt` and implement `IRAM_ATTR int __wrap_bist_ram_test_march_a(void)` in `main/app_controller.c`.
  2. Before gating `PCR_GDMA_CLK_EN` and `PCR_SPI2_CLKM_EN`, wait (`< 1 ms`) for any in-flight burst DMA transaction (`SPI_CMD_REG(2) & SPI_USR`, `SHA_BUSY_REG`, or `AES_STATE_REG == 1`, each guarded by its `PCR_*_CLK_EN` bit so an unclocked peripheral is never read on the APB bus) to complete. Do **not** poll `AHB_DMA_OUTLINK_PARK_CHx` because `bsp_audio_init()` keeps an I2S0 PDM TX circular GDMA ring running continuously (`parked=0`).
  3. Store all saved clock-gate register values (`s_saved_modem_clk_conf`, `s_saved_modem_clk_conf1`, `s_saved_modem_clk_fo`, `s_saved_pcr_gdma_conf`, `s_saved_pcr_spi2_clkm`, `s_saved_pcr_i2s_tx_clkm`) in **`.dram0.safe_ram`** (below `_heap_start`) so they are not overwritten when `bist_ram_test_march_a()` marches the stack and heap!
  4. Gate the `MODEM_SYSCON` Wi-Fi/BLE MAC & Baseband DMA clocks and `PCR_GDMA_CLK_EN` / `PCR_SPI2_CLKM_EN` / `PCR_I2S_TX_CLKM_EN` clocks (without touching any `*_rst_en` reset bits), execute `fence iorw, iorw` + pipeline drain `nop`s, call `__real_bist_ram_test_march_a()`, and restore all clock-gate registers immediately afterward.
  5. Set `CONFIG_ESP_BIST_HD_AUDIT_RAM=y` and `CONFIG_ESP_BIST_HD_RAM_PARTITION_SIZE=512` (`2 KB` partition, `4 KB` `.dram0.safe_ram` backup buffer) in `sdkconfig.defaults`, and use diff-based LVGL widget updates (`update_label_if_changed()` / `update_bg_color_if_changed()`) in `main/ui_dashboard.c` so unchanged LCD regions are never redundantly flushed over SPI2 DMA.

### [ISS-024] Remediation of Product-Level IEC 60730-1 Ed 5.1 (Class B) Safety Gaps & Hardware Dependency Audit (`PROD-GAP-1` .. `PROD-GAP-8`)
- **Iteration**: Iteration 7
- **Summary of Firmware Remediations (`SR-11` .. `SR-14`) & Hardware Improvements (`HARDWARE_IMPROVEMENTS.md`)**:
  1. **`PROD-GAP-1` (`SR-12`, Bounded I2C + Retry)**: Replaced `espressif/i2c_bus`'s unbounded `portMAX_DELAY` mutex calls with direct `60 ms` (`6 ticks` at `CONFIG_FREERTOS_HZ=100`) bounded-timeout `i2c_master_transmit_receive(..., 60)` callbacks (`bme690_i2c_read_bounded()` / `bme690_i2c_write_bounded()`) and automatic retry in `main/co2_sensor.c`. Physical bus separation between `CST816S` touch and `BME690` is documented in `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-5`).
  2. **`PROD-GAP-2` (`SR-14`, MOX Clean-Air Baseline Floor)**: Clamped downward ambient baseline adaptation in `compute_eco2_and_iaq()` (`main/co2_sensor.c`) at `>= 78%` of `s_initial_clean_baseline_ohm` (and `>= 15 kOhm` absolute floor) so slow multi-hour CO2 buildup can never be adapted away.
  3. **`PROD-GAP-4` (`SR-13`, Runtime `15 us` Dark-Pulse Test on `GPIO4`)**: Added `relay_actuator_run_dark_pulse_test()` every `30 s` while `GPIO4` is energized (`HIGH -> LOW 15 us -> sample 0 -> HIGH`) to detect post-boot shorts to `3.3V VDD` directly on the `GPIO4` pad.
  4. **`PROD-GAP-6` (`SR-13`, `PA_CTL` Readback)**: Configured `BSP_SPEAKER_EN` (`GPIO1`) once via `gpio_set_direction(BSP_SPEAKER_EN, GPIO_MODE_INPUT_OUTPUT)` after `bsp_audio_codec_speaker_init()` and verified `gpio_get_level(BSP_SPEAKER_EN)` in `buzzer_audio_task()` (`main/ui_dashboard.c`).
  5. **`PROD-GAP-7` (`SR-11`, `.dram0.bss` Bitwise-Inverted Shadow Redundancy)**: Added `app_safety_shadow_t` (`~val` complements of `state`, `app_fault_mask`, and thresholds in `main/app_controller.c` + `s_commanded_shadow` in `main/relay_actuator.c`) verified on every `app_controller_step()` cycle (`APP_FAULT_DATA_CORRUPTION`).
  6. **Hardware-Blocked Gaps (`PROD-GAP-3`, `PROD-GAP-5`, `PROD-GAP-8`) Reverted & Documented in `HARDWARE_IMPROVEMENTS.md`**:
     - `PROD-GAP-8` (`GPIO6` ADC supply monitor) was reverted because on `SCH-ESP-SensairShuttle-MainBoard-V1_0`, `GPIO6` (`ADC1_CH5`) is wired to `OPA_OUT` of the `LMV321` microphone amplifier (`HW-IMP-1`), not a clean `VCC_3V3` divider.
     - `PROD-GAP-3` (`NC` mirror contact feedback GPIO) was reverted because no external relay is attached to the bare dev board and `CN4` Pin 1 (`EXT_IO2` / `GPIO5`) is hardwired to `PWR_CTRL` (`BSP_LCD_EN`) (`HW-IMP-4`).
     - `PROD-GAP-5` (`CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=40`) was kept at `40` (`~1.0 s`) because ESP-IDF's priority-23 `wifi` driver task preempts `main_task` (`prio:10`) for `~550 ms` during `esp_wifi_start()`; hardware LP+HP dual-channel relay cut-off is specified in `HW-IMP-3`.

### [ISS-025] 200 mAh Battery Low-Power Milestone 1: Absent RGB LED Removal & On-Demand `I2S0` Codec Lifecycle (`esp_codec_dev` Pitfalls)
- **Iteration**: Low-Power Milestone 1 (`M1`)
- **Symptom / Power Drain**:
  1. `bsp_led_indicator_create()` allocated a `10 MHz` RMT channel and ran a `10 ms` (`100 Hz`) gamma-breathing `esp_timer` on `GPIO27` despite no WS2812 RGB LED being populated on the board.
  2. `buzzer_audio_init()` left `esp_codec_dev_open()` active permanently from boot, streaming `2.82 MHz` PDM zeroes via continuous circular AHB GDMA and holding `ESP_PM_APB_FREQ_MAX` / `ESP_PM_NO_LIGHT_SLEEP` locks even when no alarm was active.
- **Root Cause & Implementation Pitfalls Caught**:
  1. In `bsp_audio.c:65`, `bsp_audio_codec_speaker_init()` already calls `i2s_channel_enable(i2s_tx_chan)`, whereas `esp_codec_dev_close()` returns early without calling `i2s_channel_disable()` if `dev->output_opened == false`. Therefore, `buzzer_audio_init()` must prime `esp_codec_dev_open()` -> `esp_codec_dev_set_out_vol(100)` -> `esp_codec_dev_close()` once at boot to pre-allocate `dev->sw_vol` (satisfying MISRA-C Dir 4.12) and immediately call `i2s_channel_disable(i2s_tx_chan)`.
  2. In `esp_codec_dev.c:281` (`audio_codec_sw_vol.c:79`), `sw_vol->process()` scales the passed PCM buffer **in-place** during `VOL_TRANSITION_TIME` fade-in after each `esp_codec_dev_open()`. Passing `s_buzzer_tone_pcm` directly across repeated `open`/`close` cycles would permanently zero out the start of the static tone array; copying `s_buzzer_tone_pcm` into a scratch `s_buzzer_tx_pcm` buffer before `esp_codec_dev_write()` preserves the reference waveform across unlimited alarm cycles.
- **Fix / Rule**:
  - Removed all `led_indicator` / WS2812 code from `main/ui_dashboard.c`, saving `~28 KB` of Flash (`0x262700` -> `0x25b850`) and eliminating `100 Hz` timer wakeups.
  - Switched `buzzer_audio_task()` to open `s_spk_codec` only during `CO2_ALARM` / `PERIPH_FAULT` and close it cleanly (after flushing silence and verifying `GPIO1` `PA_CTL == 0` per `SR-13`) before parking on `ulTaskNotifyTake()`.

### [ISS-026] 200 mAh Battery Low-Power Milestone 2: FFI DFS/Tickless `WFI`, `lp_ram_seg` `0x80` PMP Alignment (`16128`), `~135 ms` BIST Cadence & Adaptive `BME690`
- **Iteration**: Low-Power Milestone 2 (`M2`)
- **Symptom / Linker & FFI Constraints**:
  1. Enabling `CONFIG_PM_ENABLE=y` caused `esp_co2_safety_demo.elf section '.rtc.text' will not fit in region 'lp_ram_seg' (overflowed by 72 bytes)` when `CONFIG_ULP_COPROC_RESERVE_MEM=16240` (`0x3F70`).
  2. Automatic PMU light sleep (`light_sleep_enable = true`) risks losing edge-triggered `PMU_LP_TRIGGER_HP` mailbox pulses during sleep transitions, switching `GPIO4` (relay) onto sleep mux, and saving/restoring locked PMP CSRs through DRAM.
  3. Increasing LP supervision interval from `10 ms` to `120 ms` (`~135 ms` loop) could miss quick `< 120 ms` button taps if `GPIO28` were only polled once per `LP_STATUS`.
- **Root Cause**:
  1. `CONFIG_PM_ENABLE=y` links `sleep_modes.c`'s `.rtc.text` (`0x50` bytes, rounded up to `0x80` = `128 B` for ESP32-C5 PMP granularity) + `12 B` `.rtc.data` into HP `lp_ram_seg` above `CONFIG_ULP_COPROC_RESERVE_MEM`. With `16240` (`0x3F70`), `16 B` were wasted aligning up to `0x3F80`, leaving only `104 B` before `0x3FE8`.
  2. In `esp_pm/Kconfig`, `CONFIG_PM_TICKLESS_IDLE_WAITI` defaults to `n`; without it, `FREERTOS_USE_TICKLESS_IDLE=y` does not suppress OS ticks when `light_sleep_enable = false`.
- **Fix / Rule**:
  1. Set `CONFIG_ULP_COPROC_RESERVE_MEM=16128` (`0x3F00`, exact `128-byte` PMP boundary) and `CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=n` in `sdkconfig.defaults`. `ulp__lp_mbox_base` lands cleanly at `0x50003E00` (locked below by TOR PMP entries 11–12 with `592 B` LP stack), while `[0x50003F00, 0x50003F90)` accommodates HP `.rtc.text`/`.rtc.data` with zero alignment waste.
  2. Enabled `CONFIG_PM_ENABLE=y`, `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y`, `CONFIG_PM_TICKLESS_IDLE_WAITI=y`, and `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_160=y`, calling `esp_pm_configure()` (`160 MHz` max / `48 MHz` XTAL min, `light_sleep_enable = false`). `esp_pm_impl_isr_hook()` automatically locks `160 MHz` on interrupt exit before `bist_hd_agent` audits run.
  3. Set `RUNTIME_INTERVAL_US=120000` (`~135 ms` loop, incommensurate with `102.4 ms` Wi-Fi DTIM; `-81%` HP RAM March duty), `CONFIG_ESP_BIST_WDT_TIMEOUT_US=250000`, `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=6` (`~1.06 s` FTTI), `INITIAL_WARMUP_LOOPS=4`, `GPIO_INTR_ANYEDGE` ISR short-press capture on `GPIO28`, and adaptive `3000 ms` (`< 650 ppm`) / `1000 ms` (`>= 650 ppm`) `BME690` forced-mode sampling with `OS_2X/2X/1X`.

### [ISS-027] 200 mAh Battery Low-Power Milestone 3: Pure Event-Driven `GPIO28` & FFI-Safe Non-Blocking LCD Idle Sleep
- **Iteration**: Low-Power Milestone 3 (`M3`)
- **Symptom / Risks Addressed**:
  1. `screen_dim_service()` rendered an `LV_OPA_70` black LVGL rectangle that saved `0 mA` on the hardwired ST7789P3 IPS backlight while leaving `LVGL tick` (`200 Hz`) and `CST816S` touch polling (`33 Hz` on shared `I2C_NUM_0`) active continuously.
  2. Calling `esp_lcd_panel_disp_sleep()` or `esp_lcd_panel_init()` directly on `main_task` blocks for `100 ms` (`vTaskDelay` inside `esp_lcd_panel_st7789.c:189/331`), and cutting `Q2` (`BSP_FEATURE_LCD = false`, `LCD_3V3 = 0V`) without stopping `lvgl_port` first triggers an `ESP_ERROR_CHECK` abort in `esp_lvgl_port_touch.c:127` or risks clamping shared `I2C_NUM_0` (`GPIO2`/`GPIO3`) via `CST816S` ESD diodes on V1.0 hardware (`HW-IMP-5`).
  3. `poll_user_button()` still performed redundant `gpio_get_level()` checks on `main_task` despite `GPIO_INTR_ANYEDGE` handling edges.
- **Fix / Rule**:
  1. Replaced `poll_user_button()` in `main/app_controller.c` with `button_gpio_isr_handler()` (`GPIO_INTR_ANYEDGE`), a one-shot `2.5 s` `esp_timer` (`s_btn_hold_timer`, `0 Hz` when idle), and lockless `dispatch_button_events()` on `main_task` (preserving `SR-11` shadow FFI and notifying `ui_dashboard_notify_activity()`).
  2. Implemented non-blocking `lcd_power_service()` (`LCD_PWR_ACTIVE` -> `LCD_PWR_SLEEPING` -> `LCD_PWR_WAKE_RAIL_WAIT` -> `LCD_PWR_WAKE_RST_WAIT` -> `LCD_PWR_WAKE_SLPOUT_WAIT`) in `main/ui_dashboard.c` (`CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC=20`):
     - Calls `lvgl_port_stop()` under `bsp_display_lock()` first, sends ST7789 `DISPOFF + SLPIN`, and probes `co2_sensor_check_bus_health()` (`20 ms` `CHIP_ID == 0x61` check on `I2C_NUM_0`) right after asserting `GPIO5 = HIGH` (`Q2` off). If V1.0 `CST816S` clamps `SDA`/`SCL`, `Q2` is restored within `< 5 ms` and safe controller sleep (`SLPIN + DISPOFF + lvgl_port_stop()`) is latched automatically.
     - Runs `lcd_power_service()` before `update_buzzer_state()` so `Q2` (`LCD_3V3` + `AUDIO_3V3`) powers on immediately at `0 ms` before `NS4150B` wakes for an alarm, and steps through `20 ms + 20 ms + 120 ms` ST7789 wake intervals via `esp_timer_get_time()` with zero `vTaskDelay()` on `main_task`.

### [ISS-028] 200 mAh Battery Low-Power Milestone 4: `WIFI_PS_MIN_MODEM`, `14 dBm` TX Cap, Batched Delta Reporting, Subsystem Pruning & `GPIO5` Conflict-Free Gate
- **Iteration**: Low-Power Milestone 4 (`M4`)
- **Symptom / Power & Hardware Observations**:
  1. `esp_wifi_set_ps(WIFI_PS_NONE)` burned `~75–95 mA` continuous RX current, `CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=n` kept the radio awake at `~80 mA` when the AP was offline, and `20 dBm` TX bursts exceeded `1.5C` (`> 300 mA`) on a `200 mAh` LiPo cell.
  2. Calling `esp_rmaker_param_update_and_report()` three times in a row (`eCO2`, `IAQ`, `Temperature`) in `rmaker_report_work_fn()` sent `6` QoS1 mTLS packets every `30 s` (`esp_rmaker_param.c:1025-1037`).
  3. During `M3` hardware verification (`terminals/4.txt`), `Q2` backlight rail off passed `BME690 I2C0 FFI PASS` cleanly, while `bsp_feature_enable(BSP_FEATURE_LCD, ...)` logged `W (...) gpio: conflict found for GPIO[5]` on each toggle because `bsp_feature_en.c` re-calls `gpio_config()`.
- **Fix / Rule**:
  1. Switched `main/iiot_rainmaker.c` to `esp_wifi_set_ps(WIFI_PS_MIN_MODEM)` and `esp_wifi_set_max_tx_power(56)` (`14.0 dBm`), paired with `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=14`, `CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=y`, `CONFIG_NETWORK_PROV_WIFI_STA_FAST_SCAN=y`, and `CONFIG_APP_NETWORK_PROV_TIMEOUT_PERIOD=3` (`3 min` BLE advertising cap).
  2. Batched all non-TS RainMaker parameters via `esp_rmaker_param_update()` followed by a single `esp_rmaker_param_update_and_report(s_param_eco2_ppm, ...)` (cutting QoS1 packets from `6` to `1–2`), added `>= 50 ppm` eCO2 delta reporting (`10 s` min gap), preserved `0 ms` immediate push alerts on `WARNING` / `CO2_ALARM` / `PERIPH_FAULT`, and increased steady-state `CONFIG_CO2_IIOT_REPORT_PERIOD_SEC` to `180 s`.
  3. Disabled unused `CONFIG_ESP_RMAKER_CONSOLE_ENABLED=n` (saving `4 KB` internal task stack + eliminating serial timeout warnings), `CONFIG_ESP_WIFI_SOFTAP_SUPPORT=n`, `CONFIG_ESP_WIFI_ENTERPRISE_SUPPORT=n`, and `CONFIG_IEEE802154_ENABLED=n` (`-63.6 KB` Flash: `0x262b20` -> `0x2532c0`).
  4. Replaced runtime `bsp_feature_enable(BSP_FEATURE_LCD, ...)` calls in `main/ui_dashboard.c` with direct `gpio_set_level(BSP_LCD_EN, ...)` (`1 = OFF`, `0 = ON`) to eliminate `GPIO[5]` `gpio_config` conflict logs.

### [ISS-029] False `CO2_ALARM` (`3765 ppm`, `Gas=1421 Ohm`) 10–25 s After `Q2` (`LCD_3V3`) Rail-Off Due to `CST816S` Brownout Glitching Shared `I2C_NUM_0` (`HW-IMP-5`)
- **Iteration**: Post-M4 Hardware Verification (`terminals/4.txt` lines 5395–5421)
- **Symptom**:
  1. `20 s` after idle (`t = 100.5 s`), `Q2` (`LCD_3V3`) turned OFF and the `+2 ms` `co2_sensor_check_bus_health()` probe passed (`BME690 I2C0 FFI PASS`).
  2. `16.7 s` later (`t = 117.2 s`), `BME690` logged `Transient BME690 read miss (rslt=2, status=0x30)`.
  3. At `t = 126.4 s` (`Sample #40`), `BME690` reported `RH=29.1%` and `Gas=1421 Ohm` (`base=139274` -> `eCO2=3765 ppm`, tripping a false `CO2_ALARM`!), and `1.1 s` later (`Sample #41`, right after `Q2` turned back ON!) `BME690` immediately read `RH=40.4%`, `Gas=130346 Ohm` (`eCO2=429 ppm`).
- **Root Cause**:
  1. **Delayed `LCD_3V3` Capacitor Bleed Into `CST816S` Brownout (`HW-IMP-5`)**: Above `~2.65 V`, the white LED backlight discharges `LCD_3V3` rapidly, so at `+2 ms` `LCD_3V3` is still `~2.65 V` and the `CHIP_ID` probe passes. Below `2.65 V`, the backlight LEDs turn off (`Vf` cutoff) and `LCD_3V3` bleeds down slowly over `10–25 s` into `CST816S`'s `~1.4–1.7 V` brownout window while parasitic-powered from `SDA`/`SCL` pull-ups. The browning-out `CST816S` intermittently pulls `SDA` low during `bme69x_get_data()` (`0x1D..0x2D`), which has **no I2C packet CRC**—corrupting `hum_lsb` (`40.4% -> 29.1%`) and `gas_range` (`139 kOhm -> 1.4 kOhm`).
  2. **Pre-Write `s_phase_start_us` Timestamp**: `trigger_forced_measurement()` previously stamped `s_phase_start_us` *before* `bme69x_set_op_mode()` with only a `10 ms` margin (`125 ms`), so a `10–15 ms` preemption by Wi-Fi scan or `BIST_HD_AUDIT_RAM` caused `bme69x_get_data()` to read while `NEW_DATA` was still `0` (`status=0x30`).
- **Fix / Rule**:
  1. **Strict Shared-Bus FFI (`main/ui_dashboard.c`)**: When `CST816S` touch is detected on shared `I2C_NUM_0` (`s_touch_handle != NULL`), latch `s_lcd_rail_gate_unsafe = true` at init so `Q2` (`LCD_3V3`) remains at a clean `3.3 V` during sleep (flushing a full `LV_OPA_COVER` black IPS screen + `lvgl_port_stop()` to stop `100 Hz` LVGL and `33 Hz` touch `I2C_NUM_0` polling); `Q2` is gated off only when `CST816S` is absent (`s_touch_handle == NULL`, or on future `HW-IMP-4`/`HW-IMP-5` hardware).
  2. **Post-Write Conversion Timestamp & `30 ms` Margin (`main/co2_sensor.c`)**: Stamp `s_phase_start_us = esp_timer_get_time()` *after* `bme69x_set_op_mode()` returns and use a `30 ms` margin (`meas_window = 145 ms`), plus `700 / 520 ppm` cadence hysteresis.
  3. **IEC 60730 `H.2.18.13` Single-Sample Spike Confirmation (`main/co2_sensor.c`)**: Any unphysical single-step jump (`gas_ohm < 0.25x` previous, `|dRH| > 15%`, or `|dT| > 5 C`) holds `eco2_ppm` steady and schedules an immediate `1 s` confirmation sample before accepting the jump.

---

## 3. Hardware Pinout & Resource Allocation Reference (ESP-SensairShuttle)

- **`GPIO1` (`BSP_SPEAKER_EN`)**: `NS4150B` Class-D speaker amplifier enable (`PA_CTL`, `GPIO_MODE_INPUT_OUTPUT` with pad readback check).
- **`GPIO2` (`BSP_I2C_SDA`) / `GPIO3` (`BSP_I2C_SCL`)**: Shared I2C bus for ShuttleBoard-BME690 (`0x76`) and LCD CST816S touch (`0x15`).
- **`GPIO4`**: External 4-pin header — allocated to **Fail-Safe Relay Actuator** (`GPIO_MODE_INPUT_OUTPUT`, pull-down enabled, `HIGH = Energized/Normal`, `LOW = De-energized/Safe`).
- **`GPIO5` (`BSP_LCD_EN`)**: Controls 1.83" LCD & Audio 3.3V power rail (`PWR_CTRL` / `Q2`). **Do NOT use `GPIO5` as a general external IO.**
- **`GPIO7` / `GPIO8`**: `I2S0` differential PDM speaker outputs (`DOUT=7`, `SPEAKER_N=8`; disabled when idle).
- **`GPIO9` (`BM_SDO` / `BSP_BUTTON_BOOT_IO`)**: Selects BME690 I2C address (`LOW = 0x76`, `HIGH = 0x77`). Keep driven/pulled LOW during BME690 I2C initialization.
- **`GPIO10` (`BM_CS`)**: Selects ShuttleBoard interface (`HIGH = I2C`, `LOW = SPI`). Must be driven HIGH for BME690 I2C operation.
- **`GPIO23`..`GPIO26`**: 1.83" ST7789P3 SPI LCD (`DATA0=23`, `PCLK=24`, `CS=25`, `DC=26`).
- **`GPIO28`**: Boot / User function button on ESP-SensairShuttle v1.0 mainboard.
