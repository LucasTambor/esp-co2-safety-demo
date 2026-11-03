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
  - [ ] **Iteration 3 (`step-3-bme690-sensor`)**: Add `espressif/bme690^1.1.0` from registry, ShuttleBoard-BME690 driver (`SDA=GPIO2`, `SCL=GPIO3`, `CS=GPIO10` HIGH, `SDO=GPIO9` LOW for `0x76`) with heater/range/stuck plausibility checks and humidity-compensated eCO2 calculation.
  - [ ] **Iteration 4 (`step-4-safety-supervisor`)**: Deterministic `safety_supervisor` state machine exposing full LP/HP telemetry (`safety_telemetry_t`: mailbox RX/TX counts, raw `LP_STATUS` hex masks, per-bit LP BIST flags, HP audit durations), eCO2 hysteresis control, relay cut-off, and Boot button fault injection.
  - [ ] **Iteration 5 (`step-5-sensairshuttle-hmi`)**: Add `espressif/esp_sensairshuttle^1.0.0` from registry, 240x284 LVGL LCD dashboard (displaying live LP<->HP mailbox telemetry, per-test LP/HP BIST matrix, eCO2 & Relay state) and WS2812 RGB LED indicator (`GPIO27`).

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
