# Functional Safety Specification & Requirements (`REQUIREMENTS.md`)

## 1. Purpose, Scope & Domain Roles

This document defines the System Hazard Analysis, Application State Transition Matrix, Fault Tolerant Time Interval (FTTI) Budget, and Functional Safety Requirements for the **Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Actuator Demo** running on the **ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8`)** development platform.

The system follows the **IEC 60730-1 Annex H (Class B)** functional safety standard and strictly adheres to the **ESP-BIST Host Diagnostics Trust Model**:
1. **LP-Core Safety Companion (`bist_hd_companion` in `main/ulp/main.c`) — The Sole Safety Supervisor**:
   - Executes deterministic self-tests (LP BIST), owns the hardware **LP Watchdog Timer (LP WDT)**, issues Q&A challenges and HP hardware catalog audits (`CPU`, `CSR`, `RAM`), verifies checkpoint deadlines, and **exclusively owns global safe-state decisions (`bist_hd_safe_state()`)**.
2. **HP-Core Host Diagnostic Agent (`bist_hd_agent`) — Background Collaborator**:
   - High-priority worker task (`priority 24`) that answers Q&A challenges, executes `DIAG_REQ` audits on HP `CPU`, `CSR`, and `RAM`, flushes pending checkpoints, and records `LP_STATUS` and audit results for the application to read.
3. **HP-Core Application Controller (`app_controller` in `main/app_controller.c`) — Supervised QM Entity**:
   - Executes the product control loop (ShuttleBoard-BME690 sensing, eCO2 hysteresis comparator, and `GPIO4` fail-safe relay actuation).
   - Evaluates application-level peripheral plausibility (`co2_sensor_service()` and `relay_actuator_verify_readback()`) and calls `bist_hd_checkpoint_reached()` **only** when peripheral checks pass.
   - Reads `LP_STATUS` and HP audit slots purely as **read-only telemetry** for serial logging and HMI display (it never duplicates or overrides the LP companion's BIST judgment).
4. **HP-Core Industrial HMI (`ui_dashboard` in `main/ui_dashboard.c`) — Non-Interfering Observer**:
   - Renders `app_telemetry_t` on the 1.83" ST7789P3 SPI LCD (`240x284`) and WS2812 RGB LED (`GPIO27`) using PSRAM-allocated LVGL draw buffers (`buff_spiram = true`) so SPI DMA never interferes with live HP internal SRAM March-A (`BIST_HD_AUDIT_RAM`).

---

## 2. System Hazard Analysis

| Hazard ID | Potential Hazard / Failure Mode | Root Cause Examples | IEC 60730 Annex H Clause | System Safe State & Mitigation |
| :--- | :--- | :--- | :--- | :--- |
| **HAZ-1** | Undetected corruption of CPU general-purpose registers or Control/Status Registers (CSRs) leading to wrong control branch or threshold calculation | Stuck-at fault, soft error (SEU), silicon degradation in LP or HP RISC-V core | **H.2.16.5** (CPU Register test) | LP Companion executes Post-Boot and Runtime CPU/CSR tests on itself and triggers `BIST_HD_AUDIT_CPU` / `BIST_HD_AUDIT_CSR` on the HP host; LP Companion enters `bist_hd_safe_state()` and resets via LP WDT on mismatch. |
| **HAZ-2** | Firmware code or constant table corruption in non-volatile memory | Flash bit-rot, incomplete programming, read-path fault | **H.2.19.3.1** (Invariant memory check via CRC) | Compute CRC-32 (`0x04C11DB7`) over `.flash.text` and `.flash.rodata` at build time (`bist_add_crc_postbuild`) and verify at post-boot (`bist_flash_test`). |
| **HAZ-3** | Silent corruption of safety state variables, stack frames, or mailbox buffers in volatile SRAM | Stuck-at, transition, or coupling faults in LP SRAM or HP internal SRAM | **H.2.19.6** (Variable memory check: March X / March A / Abraham) | LP Companion runs full March X + Abraham at boot, windowed March A + Abraham at runtime, and triggers live HP DRAM March A (`BIST_HD_AUDIT_RAM`) on the HP host. |
| **HAZ-4** | Stack overflow corrupting adjacent `.bss`/`.data` memory | Unbounded recursion, unexpected ISR nesting, excessive local allocation | **H.2.19.6 / H.2.18** | Place deterministic canary words at stack boundaries (`bist_cpu_stack_overflow_init`) and verify integrity every runtime cycle (`bist_cpu_stack_overflow_check`). |
| **HAZ-5** | HP host processor hang, task starvation, priority inversion, or runaway execution | RTOS deadlock, infinite loop, ISR storm, clock glitch | **H.2.18.10.4** (Windowed watchdog, logical monitoring, temporal supervision) | LP Companion challenges HDA via deterministic Q&A (`BIST_HD_AUDIT_QA`), enforces IRQ latency budget (`<= 5000 us`), verifies monotonic alive checkpoints (`BIST_HD_AUDIT_CHECKPOINT`), and withholds LP WDT feed (`50 ms` timeout) on any violation. |
| **HAZ-6** | Relay actuator GPIO pin stuck HIGH (shorted to `VDD`), stuck LOW (shorted to `GND`), or output latch mismatch, preventing safe cutoff | External wiring short, ESD pad damage, GPIO peripheral register corruption, LP UART pin mux conflict | **H.2.16.7** (Digital I/O plausibility & readback check) | Configure `GPIO4` (`CONFIG_CO2_RELAY_GPIO`) as `GPIO_MODE_INPUT_OUTPUT` with internal pull-down; wire relay in fail-safe **De-Energize to Trip** polarity; verify `gpio_get_level()` matches commanded state at startup and on every runtime cycle prior to calling `bist_hd_checkpoint_reached()`. |
| **HAZ-7** | Detached, unpowered, unheated, out-of-range, or frozen environmental/CO2 sensor causing silent under-reporting of hazardous CO2 levels | Disconnected ShuttleBoard-BME690 daughterboard, I2C bus fault (`SDA`/`SCL`), MOX heater failure, ADC/register freeze | **H.2.16.7 / H.2.18** (Input/Sensor plausibility & communication monitoring) | Verify BME690 I2C ACK and `chip_id == 0x61`, verify MOX heater stability (`BME69X_GASM_VALID_MSK | BME69X_HEAT_STAB_MSK`), enforce physical bounds (`T`, `RH`, `P`, `Gas`), detect frozen consecutive samples (`CONFIG_CO2_STUCK_SAMPLE_LIMIT`), and force relay de-energization + withhold checkpoints on any plausibility fault. |
| **HAZ-8** | Relay contact chatter / rapid oscillation when ambient CO2 hovers near the alarm threshold | Sensor noise or turbulent airflow around the trip setpoint | **H.2.18** (Deterministic state transition & hysteresis control) | Enforce a deadband hysteresis (`CONFIG_CO2_HYSTERESIS_PPM = 150 ppm`) below `CONFIG_CO2_ALARM_THRESHOLD_PPM` (`1000 ppm`) and optional manual operator acknowledgement (`CONFIG_CO2_RELAY_MANUAL_LATCH`) before re-energizing the relay. |
| **HAZ-9** | QM HMI / LCD DMA activity corrupting internal SRAM during `BIST_HD_AUDIT_RAM` or blocking the control loop | SPI LCD DMA writing into internal DRAM while CPU interrupts are masked during March-A, or LVGL mutex contention | **H.2.19.6 / FFI** (Freedom From Interference) | Allocate LVGL draw buffers in external 8 MB PSRAM (`buff_spiram = true`) outside `_bist_hp_ram_start`..`_bist_hp_ram_end`, and use non-blocking `5 ms` lock timeouts (`bsp_display_lock(5)`) in `ui_dashboard_update()`. |
| **HAZ-10** | QM IIoT network stack (Wi-Fi 6, BLE, mbedTLS, MQTT) delaying safety loop checkpoints, exhausting internal SRAM during `BIST_HD_AUDIT_RAM`, or issuing unsafe remote relay/threshold commands | Blocking network connect call, TLS handshake buffers in internal SRAM, or unauthorized/invalid remote parameter write | **H.2.18 / FFI** (Freedom From Interference & Input Plausibility) | Run `app_network_start()` in a separate task; route Wi-Fi/LWIP and mbedTLS allocations to PSRAM (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y`, `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y`); offload MQTT reports to `esp_rmaker_work_queue_add_task()`; enforce `PROP_FLAG_READ` on relay state and clamp remote thresholds via `app_controller_set_thresholds()`. |

---

## 3. Application Controller State Transition Matrix (`app_controller`)

```mermaid
stateDiagram-v2
    [*] --> APP_STATE_INIT : Power-On / Reset (GPIO4 = LOW)
    APP_STATE_INIT --> APP_STATE_NORMAL : LP Post-Boot Status Received + I/O Self-Test + BME690 Init + Warmup Loops PASS (GPIO4 = HIGH)
    APP_STATE_INIT --> APP_STATE_PERIPH_FAULT : Relay I/O or BME690 Init Fails (GPIO4 = LOW, Withhold Checkpoints)

    APP_STATE_NORMAL --> APP_STATE_WARNING : eCO2 >= 800 ppm (GPIO4 = HIGH)
    APP_STATE_WARNING --> APP_STATE_NORMAL : eCO2 < 800 ppm (GPIO4 = HIGH)

    APP_STATE_NORMAL --> APP_STATE_CO2_ALARM : eCO2 >= 1000 ppm (GPIO4 = LOW)
    APP_STATE_WARNING --> APP_STATE_CO2_ALARM : eCO2 >= 1000 ppm (GPIO4 = LOW)

    APP_STATE_CO2_ALARM --> APP_STATE_NORMAL : eCO2 <= 850 ppm [& Button Ack if Latch=y] (GPIO4 = HIGH)

    APP_STATE_NORMAL --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)
    APP_STATE_WARNING --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)
    APP_STATE_CO2_ALARM --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)

    APP_STATE_PERIPH_FAULT --> [*] : LP Companion Detects Missed Checkpoint Deadline -> LP WDT Hardware Reset (~425 ms max)
```

| State | Relay Coil (`GPIO4`) | RGB LED (`GPIO27`) | LCD Top Banner | Alive Checkpoints (`bist_hd_checkpoint_reached`) |
| :--- | :---: | :---: | :---: | :---: |
| **`APP_STATE_INIT`** | `LOW (0)` (OPEN / Safe) | Solid Blue | `BOOT BIST INIT` (Blue) | Sent during 10-loop startup warmup |
| **`APP_STATE_NORMAL`** | `HIGH (1)` (CLOSED / Normal) | Slow Breathe Green | `NORMAL - SAFE` (Green) | Active every loop |
| **`APP_STATE_WARNING`** | `HIGH (1)` (CLOSED / Normal) | Slow Blink Amber | `CO2 WARNING` (Amber) | Active every loop |
| **`APP_STATE_CO2_ALARM`** | `LOW (0)` (OPEN / Safe) | Fast Blink Red | `CO2 ALARM - TRIP` (Red) | Active every loop (MCU & peripherals healthy; process tripped) |
| **`APP_STATE_PERIPH_FAULT`** | `LOW (0)` (OPEN / Safe) | Fast Blink Red | `PERIPHERAL FAULT` / `FAULT: HANG INJ` (Red) | **Withheld (`LP_LINK_CKPT_WITHHELD`)** -> LP WDT resets SoC |

---

## 4. Fault Tolerant Time Interval (FTTI) & Timing Budget

| Timing Parameter | Configuration Symbol | Configured Value | Safety Rationale |
| :--- | :--- | :--- | :--- |
| **LP Companion Loop Cadence** | `RUNTIME_INTERVAL_US` + BIST execution | `~25 ms` per loop | Determines the base supervision tick of the LP safety companion. |
| **LP Hardware Watchdog Timeout** | `CONFIG_ESP_BIST_WDT_TIMEOUT_US` | `50,000 us` (`50 ms`) | Hardware reset deadline after the LP companion enters `bist_hd_safe_state()` and stops feeding `lp_wdt_feed()`. |
| **Q&A Challenge Window** | `CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US` | `10,000 us` (`10 ms`) | Maximum round-trip window for the HP agent to compute `bist_hd_challenge_answer()`. |
| **Q&A IRQ Latency Budget** | `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US` | `5,000 us` (`5 ms`) | Detects interrupt storms or priority inversions on the HP core before full starvation occurs. |
| **HP Diagnostic Audit Timeout** | `CONFIG_ESP_BIST_HD_DIAG_TIMEOUT_US` | `1,000,000 us` (`1000 ms`) | Accommodates full live HP DRAM March-A (`~10–20 ms`) while LP companion feeds LP WDT during the wait. |
| **Alive Checkpoint Deadline** | `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS` | `15 loops` (`~375 ms`) | Accommodates post-boot HP peripheral init (`~80 ms` BME690) after `BIST_HD_BIT_POSTBOOT` while bounding worst-case HP main-loop hang detection + LP WDT reset to `~375 ms + 50 ms = ~425 ms` (well inside the `< 1000 ms` gas/HVAC actuator FTTI). |

---

## 5. Safety Requirements Specification (Complete: Iterations 1–5)

### SR-1: CPU & CSR Register Integrity (IEC 60730 H.2.16.5)
- **Description**: Both the LP RISC-V safety companion and the HP RISC-V application processor shall verify the integrity of general-purpose CPU registers (`x1`–`x31`) and Control and Status Registers (CSRs) against stuck-at and coupling faults.
- **Implementation**: LP companion runs `bist_cpu_regs_test()` and `bist_cpu_csr_regs_test()` at post-boot and runtime; HDA executes `BIST_HD_AUDIT_CPU` and `BIST_HD_AUDIT_CSR` on `DIAG_REQ`.
- **Fault Reaction**: Owned by the LP Safety Companion (`bist_hd_safe_state()` -> LP WDT hardware reset).

### SR-2: Non-Volatile Program & Constant Integrity (IEC 60730 H.2.19.3.1)
- **Description**: Invariant code (`.flash.text`) and read-only data (`.flash.rodata`) of the LP safety companion shall be verified prior to entering normal supervision via IEEE 802.3 CRC-32 (`bist_add_crc_postbuild` + `bist_flash_test()`, `BIST_HD_BIT_FLASH`).

### SR-3: Volatile Memory (SRAM) Integrity (IEC 60730 H.2.19.6)
- **Description**: Static RAM used by the LP safety companion and HP host processor shall be tested for stuck-at, transition, and coupling faults both at startup (`March X` + `Abraham`) and periodically during runtime (`March A` + `Abraham` on LP SRAM; live HP DRAM `March A` via `BIST_HD_AUDIT_RAM`).

### SR-4: Stack Overflow Detection (IEC 60730 H.2.19.6 / H.2.18)
- **Description**: The LP safety companion stack shall be monitored continuously for overflow or underflow via sentinel words (`bist_cpu_stack_overflow_init` / `bist_cpu_stack_overflow_check`, `BIST_HD_BIT_STACK`).

### SR-5: Temporal & Logical Host Supervision — LP WDT, Q&A, IRQ Latency & Checkpoints (IEC 60730 H.2.18.10.4)
- **Description**: The LP safety companion shall supervise the execution liveness, interrupt responsiveness, and control-flow progression of the HP host processor using a `50 ms` LP WDT, keyed CRC-32 Q&A challenges (`10 ms` window, `5 ms` IRQ latency budget), and monotonic alive checkpoints (`CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=15`).

### SR-6: Digital I/O & Fail-Safe Relay Actuator Plausibility (IEC 60730 H.2.16.7)
- **Description**: The relay actuator digital output (`CONFIG_CO2_RELAY_GPIO=4`) shall default to the de-energized safe state (`LOW` / `0V`) on reset, boot, CO2 alarm, or fault, and its physical pad voltage shall be verified against the commanded output latch on every control cycle (`GPIO_MODE_INPUT_OUTPUT` + `relay_actuator_verify_readback()`).

### SR-7: Environmental & eCO2 Sensor Plausibility Diagnostics (IEC 60730 H.2.16.7 / H.2.18)
- **Description**: The ShuttleBoard-BME690 environmental and gas sensor (`SDA=GPIO2`, `SCL=GPIO3`, `BM_CS=GPIO10` HIGH, `BM_SDO=GPIO9` LOW) shall undergo continuous non-blocking communication, chip-ID (`0x61`), heater stability (`BME69X_GASM_VALID_MSK | BME69X_HEAT_STAB_MSK`), physical range, and frozen-sample plausibility checks (`co2_sensor_service()`).

### SR-8: Supervised Application Control, Telemetry & Fault-Injection Verification (IEC 60730 H.2.18)
- **Description**: The supervised application controller (`main/app_controller.c`) shall execute eCO2 hysteresis control, gate `bist_hd_checkpoint_reached()` on peripheral plausibility, collect read-only LP/HP BIST telemetry (`app_telemetry_t`), and provide a user button mechanism (`GPIO28`) to test fail-closed checkpoint starvation on target hardware.

### SR-9: Non-Interfering Industrial HMI, Audible Alarm Buzzer & Visual Diagnostic Telemetry (IEC 60730 FFI / MISRA-C Dir 4.12)
- **Description**: The local HMI (`main/ui_dashboard.c`) on the ESP-SensairShuttle 1.83" ST7789P3 LCD (`240x284`), WS2812 RGB LED (`GPIO27`), and I2S PDM Speaker (`GPIO1`/`GPIO7`/`GPIO8`) shall display real-time process values, relay contact and pad readback status, buzzer state (`BUZ:ON/OFF`), LP<->HP mailbox frame counters, and individual per-test LP/HP BIST status without interfering with `BIST_HD_AUDIT_RAM` or delaying `bist_hd_checkpoint_reached()`.
- **Implementation**:
  - LVGL framebuffers are allocated in 8 MB PSRAM (`buff_spiram = true`, `CONFIG_SPIRAM=y`), keeping LCD SPI buffers outside internal SRAM (`_bist_hp_ram_start`..`_bist_hp_ram_end`).
  - `ui_dashboard_update()` uses a bounded `5 ms` LVGL mutex lock (`bsp_display_lock(5)`) and `200 ms` refresh throttling.
  - Audible alarm tone generation runs in a static-lifecycle FreeRTOS task (`buzzer_audio_task`) that blocks indefinitely on `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` (0% CPU usage when idle, avoiding runtime heap allocation/deallocation or I2S mutex leaks from `vTaskDelete`) and wakes via `xTaskNotifyGive()` only when `APP_STATE_CO2_ALARM` or `APP_STATE_PERIPH_FAULT` is entered.

### SR-10: Safety-Isolated IIoT Cloud Telemetry, On-Screen QR Provisioning & Clamped Remote Control (IEC 60730 FFI / H.2.18)
- **Description**: The ESP RainMaker IIoT subsystem (`main/iiot_rainmaker.c`) and swipeable Screen 2 QR code display (`main/ui_dashboard.c`) shall provide BLE Assisted Claiming, Wi-Fi 6 cloud connectivity, mobile push alerts, and remote parameter access without compromising the `10 ms` supervision loop, `BIST_HD_AUDIT_RAM`, or fail-safe relay actuation.
- **Implementation**:
  - Allocates Wi-Fi/LWIP and mbedTLS buffers in 8 MB PSRAM (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y`, `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y`).
  - Offloads all cloud parameter updates and push alerts (`esp_rmaker_raise_alert`) to the RainMaker work queue (`esp_rmaker_work_queue_add_task`).
  - Enforces read-only relay status (`PROP_FLAG_READ`), conditional alarm unlatch (`app_controller_acknowledge_alarm()`), and hysteresis-clamped threshold updates (`app_controller_set_thresholds()`).

---

## 6. Complete Traceability Matrix (Iterations 1–6)

| Requirement ID | IEC 60730 Clause | Kconfig Symbol(s) | Source File(s) & Function(s) | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| **SR-1** | H.2.16.5 | `CONFIG_ESP_BIST_CPU_REG_TEST`, `CONFIG_ESP_BIST_CPU_CSR_REG_TEST`, `CONFIG_ESP_BIST_HD_AUDIT_CPU`, `CONFIG_ESP_BIST_HD_AUDIT_CSR` | `main/ulp/main.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `LP:REG`, `LP:CSR`, `HP:CPU`, and `HP:CSR` badges are green on LCD and `PASS` in serial monitor. |
| **SR-2** | H.2.19.3.1 | `CONFIG_ESP_BIST_MEMORY_FLASH_TEST` | `main/ulp/CMakeLists.txt` (`bist_add_crc_postbuild`), `main/app_controller.c` | Verify `LP:CRC` badge is green on LCD and `FLASH_CRC : PASS` at post-boot. |
| **SR-3** | H.2.19.6 | `CONFIG_ESP_BIST_MEMORY_RAM_TEST`, `CONFIG_ESP_BIST_RAM_PARTITION_SIZE=64`, `CONFIG_ESP_BIST_HD_AUDIT_RAM` | `main/ulp/main.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `LP:MAR`, `LP:ABR`, and `HP:RAM` badges are green on LCD and `RAM=10ms..20ms` in serial log. |
| **SR-4** | H.2.19.6 / H.2.18 | `CONFIG_ESP_BIST_STACK_TEST` | `main/ulp/main.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `LP:STK` badge is green on LCD every runtime cycle. |
| **SR-5** | H.2.18.10.4 | `CONFIG_ESP_BIST_WDT_TIMEOUT_US=50000`, `CONFIG_ESP_BIST_HD_AUDIT_QA`, `CONFIG_ESP_BIST_HD_AUDIT_CHECKPOINT`, `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=15` | `main/ulp/main.c`, `main/app_controller.c` (`app_controller_step`, `emit_checkpoint`) | Verify `MBX:ACTIVE | QA/IRQ:OK` and incrementing `RX` / `CKPT` counters on LCD; verify Exercise 2 button long-press triggers LP WDT reset. |
| **SR-6** | H.2.16.7 | `CONFIG_CO2_RELAY_GPIO=4` | `main/relay_actuator.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `RELAY: CLOSED (1)` and `IO4 RDBK: OK` on LCD in normal state, and Exercise 3 fault lockout when `GPIO4` is shorted to `GND`. |
| **SR-7** | H.2.16.7 / H.2.18 | `CONFIG_CO2_I2C_SDA_GPIO=2`, `CONFIG_CO2_I2C_SCL_GPIO=3`, `CONFIG_CO2_SAMPLE_PERIOD_MS=1000`, `CONFIG_CO2_STUCK_SAMPLE_LIMIT=15` | `main/co2_sensor.c` (`co2_sensor_init`, `co2_sensor_service`, `validate_sample_plausibility`) | Verify live `ppm`, `T`, `RH`, `G`, `IAQ`, and `SENS: OK` on LCD and serial monitor. |
| **SR-8** | H.2.18 | `CONFIG_CO2_WARNING_THRESHOLD_PPM=800`, `CONFIG_CO2_ALARM_THRESHOLD_PPM=1000`, `CONFIG_CO2_HYSTERESIS_PPM=150`, `CONFIG_CO2_BUTTON_GPIO=28` | `main/app_controller.c` (`evaluate_co2_control_logic`, `poll_user_button`, `app_controller_inject_hang_fault`) | Execute Exercise 1 (breathe on sensor -> `CO2 ALARM - TRIP` at `>= 1000 ppm`, relay opens, recovers `<= 850 ppm`) and Exercise 2 (hold `GPIO28` 2.5s -> LP WDT reset). |
| **SR-9** | FFI / H.2.19.6 | `CONFIG_SPIRAM=y`, `CONFIG_LV_FONT_MONTSERRAT_12=y`, `CONFIG_LV_FONT_MONTSERRAT_28=y`, `CONFIG_LV_USE_TILEVIEW=y`, `CONFIG_LV_USE_QRCODE=y` | `main/ui_dashboard.c` (`ui_dashboard_init`, `ui_dashboard_update`) | Verify 240x284 LCD 2-screen tileview and WS2812 RGB LED update smoothly while `HP:RAM` March-A and `QA/IRQ` latency checks remain green. |
| **SR-10** | FFI / H.2.18 | `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y`, `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y`, `CONFIG_ESP_RMAKER_ASSISTED_CLAIM=y`, `CONFIG_CO2_IIOT_REPORT_PERIOD_SEC=30` | `main/iiot_rainmaker.c`, `main/app_controller.c` (`app_controller_set_thresholds`) | Swipe left on LCD to scan QR code in ESP RainMaker app; verify cloud telemetry, push alerts on CO2 alarm, and safety clamping of remote threshold sliders. |
