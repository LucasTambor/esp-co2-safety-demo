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

### [ISS-013] Avoiding I2C0 Bus Conflict Between `bsp_display_start()` (CST816S Touch) and `espressif/bme690` (`i2c_bus`)
- **Iteration**: Iteration 5
- **Symptom / Risk**: `bsp_display_start()` in `espressif/esp_sensairshuttle` calls `bsp_display_indev_touch_init()`, which calls `bsp_i2c_init()` on `I2C_NUM_0` (`GPIO2`/`GPIO3`) and probes a CST816S touch controller (`0x15`, not present on the non-touch display kit).
- **Fix / Rule**: In `main/ui_dashboard.c`, initialize LVGL (`lvgl_port_init`), the ST7789P3 SPI panel (`bsp_display_new` + `esp_lcd_panel_disp_on_off`), and register the display (`lvgl_port_add_disp`) directly without calling `bsp_display_indev_touch_init()`, and allocate the LVGL draw buffer in PSRAM (`buff_spiram = true`) to satisfy `[ISS-004]`.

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

---

## 3. Hardware Pinout & Resource Allocation Reference (ESP-SensairShuttle)

- **`GPIO2` (`BSP_I2C_SDA`) / `GPIO3` (`BSP_I2C_SCL`)**: Shared I2C bus for ShuttleBoard-BME690 (`0x76`) and external I2C header.
- **`GPIO4`**: External 4-pin header — allocated to **Fail-Safe Relay Actuator** (`GPIO_MODE_INPUT_OUTPUT`, pull-down enabled, `HIGH = Energized/Normal`, `LOW = De-energized/Safe`).
- **`GPIO5` (`BSP_LCD_EN`)**: Controls 1.83" LCD power (`PWR_CTRL`). **Do NOT use `GPIO5` as a general external IO.**
- **`GPIO9` (`BM_SDO` / `BSP_BUTTON_BOOT_IO`)**: Selects BME690 I2C address (`LOW = 0x76`, `HIGH = 0x77`). Keep driven/pulled LOW during BME690 I2C initialization.
- **`GPIO10` (`BM_CS`)**: Selects ShuttleBoard interface (`HIGH = I2C`, `LOW = SPI`). Must be driven HIGH for BME690 I2C operation.
- **`GPIO23`..`GPIO26`**: 1.83" ST7789P3 SPI LCD (`DATA0=23`, `PCLK=24`, `CS=25`, `DC=26`).
- **`GPIO27` (`BSP_LED_RGB_IO`)**: Addressable WS2812 RGB LED.
- **`GPIO28`**: Boot / User function button on ESP-SensairShuttle v1.0 mainboard.
