# Product-Level IEC 60730-1 (Class B) Functional Safety Gap Analysis (`SAFETY_GAPS_REPORT.md`)

- **Project**: Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Actuator Demo (`esp-co2-safety-demo`)
- **Target Hardware**: ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8` + `ShuttleBoard-BME690` + `ST7789P3` LCD + External Fail-Safe Relay)
- **Reference Standard**: IEC 60730-1 / EN 60730-1 Annex H, Table H.1 (*Requirements for Electronic Controls Declared as Class B Control Functions*)

---

## 1. Architectural Boundary: Generic `espressif/esp-bist` Library vs. Product Application

To certify an embedded appliance or industrial controller under **IEC 60730-1 Annex H (Class B)**, responsibilities are divided between two distinct layers:

```mermaid
flowchart TB
    subgraph ProductLayer ["Product Hardware & Application Layer (This Report: SAFETY_GAPS_REPORT.md)"]
        P1["External Sensor & Bus Isolation<br/>(BME690 MOX drift, I2C bus recovery, CST816S touch isolation)"]
        P2["External Actuator & Feedback Loop<br/>(Forcibly guided relay mirror contact, 20 us dark-pulse test, buzzer monitoring)"]
        P3["Application Safety Data & NVM Integrity<br/>(Inverted-copy state variables, CRC-protected NVS thresholds)"]
        P4["Board Power & Dual-Channel Cut-Off<br/>(Hardware brownout/supply supervisor, AND-gated LP_IO + HP GPIO4 relay drive)"]
    end

    subgraph LibraryLayer ["Generic MCU Safety Library Layer (ESP_BIST_IMPROVEMENTS.md)"]
        L1["MCU Core & Register Self-Tests<br/>(LP/HP CPU Regs, CSRs, PMP/PMA Readback, Program Counter)"]
        L2["MCU Memory & Bus-Master Quiescing<br/>(LP/HP SRAM March-X/A & Abraham, .safe_ram self-test, DMA clock gating, Flash/IRAM CRC)"]
        L3["MCU Clock, Watchdog & Temporal Supervision<br/>(LP WDT, Q&A Challenge, IRQ Latency, XTAL vs RTC_SLOW_CLK cross-check)"]
    end

    ProductLayer -->|"Gates alive checkpoints & registers callbacks"| LibraryLayer
```

- **What Belongs in `ESP_BIST_IMPROVEMENTS.md` (Generic MCU & OS Supervision Library)**:
  - Everything internal to the Espressif SoC (`CPU`, `CSR`, `PC`, `PMP/PMA`, `Flash/IRAM CRC`, `SRAM March-A/X/Abraham` over `.data`/`.bss`/heap, `.safe_ram` self-test, hardware DMA clock quiescing during RAM March, `XTAL` vs `RTC_SLOW_CLK` frequency cross-check, and generic task stack/IRQ storm hooks).
- **What Belongs in `SAFETY_GAPS_REPORT.md` (Product-Specific Hardware & Application Gaps — This Document)**:
  - Everything specific to the **CO2 Safety Monitor product**, the **ESP-SensairShuttle board integration**, **external sensor physics (`BME690`)**, **shared board buses (`I2C_NUM_0`)**, **external relay circuitry (`GPIO4`)**, **audible alarm verification (`NS4150B`)**, and **application-level data/NVS redundancy**.

---

## 2. Product-Level Safety Gaps (Application & Hardware Responsibilities)

### 2.1 Sensor Physics & Shared Peripheral Bus Gaps (IEC 60730-1 Table H.1 Component 7 — Input/Output & Communication)

#### `PROD-GAP-1` (CRITICAL): Shared `I2C_NUM_0` Bus Contention & Unbounded Mutex Wait Between QM Touch (`CST816S`) and Safety Sensor (`BME690`)
- **Current Product Implementation**:
  - On the ESP-SensairShuttle mainboard, `I2C_NUM_0` (`SDA=GPIO2`, `SCL=GPIO3`) is shared between the **CST816S capacitive touch controller (`0x15`)** (polled by the QM `LVGL` task for swiping between Screen 1 and the Screen 2 QR code) and the **ShuttleBoard-BME690 safety sensor (`0x76`)** (polled by the supervised safety loop in `main/co2_sensor.c`).
  - Furthermore, `espressif/bme690` uses `espressif/i2c_bus` (`i2c_bus_v2.c:77`), which acquires `i2c_bus->mutex` with `portMAX_DELAY` (`I2C_BUS_MUTEX_TAKE_MAX_DELAY`), while `esp_lcd_touch_cst816s` calls `i2c_master_transmit_receive()` directly on the underlying `i2c_master_bus_handle_t`.
- **Why This Blocks Product Certification (FFI Violation)**:
  - Under IEC 60730-1 Freedom From Interference (FFI), a non-safety QM HMI component (the capacitive touch panel) must not share an unisolated physical communication bus with the primary safety sensor without hardware/software fault containment.
  - If the CST816S touch controller latches `SDA` low due to ESD or if an I2C transaction stalls, the safety sensor cannot be read. While the LP Safety Companion will ultimately reset the SoC when `main_task` blocks past the checkpoint deadline, a single stuck `SDA` line on the touch controller will cause a permanent reboot loop instead of isolating the QM touch panel and de-energizing the relay gracefully.
- **Required Product Remediation**:
  1. Replace `i2c_bus` `portMAX_DELAY` calls with bounded-timeout `i2c_master_transmit_receive(..., timeout_ms = 5)` calls.
  2. Implement an **I2C Bus Recovery routine** in `main/co2_sensor.c`: if `I2C_NUM_0` returns `ESP_ERR_TIMEOUT` or bus-busy, bit-bang 9 clock pulses on `SCL (GPIO3)` + a `STOP` condition (`i2c_master_bus_reset()`) to release a stuck `SDA` line.
  3. Gate touch polling (`lv_indev_enable(touch_indev, false)`) or power-cycle `LCD_3V3` (`GPIO5` `PWR_CTRL`) if the touch controller causes repeated I2C bus errors.

#### `PROD-GAP-2` (HIGH): Single-Sensor MOX Gas Conductance Drift & Poisoning (`BME690` vs. Redundant / NDIR Sensing)
- **Current Product Implementation**:
  - `main/co2_sensor.c` uses a single Bosch `BME690` heated metal-oxide (MOX) sensor (`320 C` hotplate) and computes equivalent CO2 (`eCO2`) from the ratio `gas_resistance_ohm / gas_baseline_ohm` (`compute_eco2_and_iaq()`, lines 115–194).
  - When `raw_ratio > 0.85f`, the clean-air baseline adapts downward at `1.5%` per sample (`*baseline_inout = (*baseline_inout * 0.985f) + (gas_ohm * 0.015f)`).
- **Why This Blocks Product Certification**:
  1. **Gradual Buildup Masking**: If ambient CO2/VOC concentration in a sealed room increases very slowly (`< 1%` resistance drop per minute over several hours), the `1.5%` downward baseline tracker will continuously adapt `gas_baseline_ohm` downward along with `gas_ohm`, keeping `ratio > 0.85f` (`eCO2 = 400 ppm`) and **masking a slow hazardous buildup**!
  2. **MOX Catalyst Poisoning / True CO2 Blindness**: A MOX sensor responds to reducing gases (VOCs, H2, CO, exhaled breath volatiles) rather than absorbing \(4.26\,\mu\text{m}\) infrared light from \(\text{CO}_2\) molecules directly, and MOX surfaces can be poisoned by siloxanes (HMDS) while remaining inside the `[500 Ohm .. 50 MOhm]` static range check.
- **Required Product Remediation**:
  1. Remove continuous downward baseline adaptation during unventilated occupancy (or cap maximum downward baseline drift to `<= 5%` per 24-hour window and enforce an absolute minimum `gas_baseline_ohm` floor calibrated in NVS).
  2. For industrial CO2 safety shutoff certification, pair the `BME690` with a true NDIR/photoacoustic CO2 sensor (e.g., Sensirion SCD41 / Senseair S8 on I2C) and cross-check both channels (`|CO2_A - CO2_B| <= tolerance`).

---

### 2.2 Actuator & Output Verification Gaps (IEC 60730-1 Table H.1 Component 6 — External Digital I/O & Relay)

#### `PROD-GAP-3` (HIGH): No Mechanical Relay Contact Feedback (Welded-Contact & Driver-Transistor Blind Spot)
- **Current Product Implementation**:
  - `relay_actuator_verify_readback()` (`main/relay_actuator.c`) configures `GPIO4` as `GPIO_MODE_INPUT_OUTPUT` and verifies `gpio_get_level(GPIO_NUM_4) == commanded_level`.
- **Why This Blocks Product Certification**:
  - `gpio_get_level(GPIO_NUM_4)` only verifies the physical voltage at the **MCU pin (`GPIO4`)** upstream of the relay driver transistor/optocoupler and mechanical relay contacts.
  - Under IEC 60730-1 / IEC 61508 single-fault analysis, two high-probability external hardware faults occur downstream of `GPIO4`:
    1. **Welded Relay Contacts**: Inductive load arcing welds the `COM`–`NO` relay contacts closed. When a CO2 alarm occurs, `GPIO4` drops to `0 V` (`relay_actuator_verify_readback()` passes!), the relay coil de-energizes, **but the welded `COM`–`NO` contacts remain closed** and the hazard stays powered.
    2. **Shorted Driver MOSFET/NPN**: The transistor driving the relay coil fails shorted Collector-to-Emitter / Drain-to-Source while `GPIO4` is `0 V`.
- **Required Product Remediation**:
  - Use a **forcibly guided safety relay (IEC 61810-3 / EN 50205)** whose Normally-Closed (`NC`) auxiliary mirror contact is mechanically linked to the Normally-Open (`NO`) load contact, and wire the `NC` mirror contact to the second external header pin (**`EXT_IO2`**) as a digital input:
    - When `GPIO4 == HIGH` (Energized), verify `NC_mirror_pin == LOW` within `20 ms`.
    - When `GPIO4 == LOW` (De-energized / Safe), verify `NC_mirror_pin == HIGH` within `20 ms`.

#### `PROD-GAP-4` (MEDIUM): No Runtime "Dark-Pulse" Test on `GPIO4` to Detect Post-Boot Shorts to `3.3V` (`VDD`)
- **Current Product Implementation**:
  - `relay_actuator_self_test()` verifies that `GPIO4` can be driven `LOW (0)` at boot before energizing the relay.
  - Once the system enters `APP_STATE_NORMAL`, `GPIO4` is driven continuously `HIGH (1)` for hours, days, or weeks.
- **Why This Blocks Product Certification**:
  - While `GPIO4` is commanded `HIGH (1)`, `gpio_get_level(GPIO_NUM_4)` expects `1`. If an external wiring fault shorts `GPIO4` to `3.3V` (`Pin 3: VDD` on the adjacent pin of connector `CN4`!) *after* boot, `gpio_get_level(GPIO_NUM_4)` still reads `1`. The stuck-high fault remains completely latent until a CO2 alarm occurs and the MCU attempts to drive `GPIO4 = LOW`—at which point `GPIO4` cannot drop low!
- **Required Product Remediation**:
  - In `main/relay_actuator.c`, execute a periodic **sub-millisecond dark-pulse diagnostic** (e.g., once every `60 s` while `s_energized == true`):
    1. Drive `GPIO4 = LOW`.
    2. Wait `15 us` (`esp_rom_delay_us(15)`).
    3. Read `int level = gpio_get_level(GPIO_NUM_4);`.
    4. Immediately restore `GPIO4 = HIGH`.
    5. Because a mechanical relay armature has `3,000–10,000 us` (`3–10 ms`) of magnetic/mechanical release inertia, a `15 us` pulse never drops out the relay contacts, yet immediately detects an external short between `GPIO4` (Pin 2) and `VDD` (Pin 3) on header `CN4`!

#### `PROD-GAP-5` (MEDIUM): Single-Channel Relay Actuation (No Direct LP-Core Hardware Cut-Off Gate)
- **Current Product Implementation**:
  - Only the HP core drives `GPIO4` (`main/relay_actuator.c`). When the HP core fails or withholds checkpoints, the LP Safety Companion stops feeding the `50 ms` LP WDT, which resets the SoC and returns `GPIO4` to its pull-down `LOW` state after `~1.05 s` (`40` loops + `50 ms` WDT).
- **Why This Matters for Certification**:
  - If the external relay driver stage is controlled solely by `GPIO4`, the LP Safety Companion cannot cut off the relay directly without resetting the entire SoC, and the total Fault Tolerant Time Interval (FTTI) is `~1.05 s` (`CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=40`).
- **Required Product Remediation**:
  - Reduce `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS` back to `10–15` (`~250–375 ms`) once Phase 2 RainMaker startup has completed, and optionally wire a second enable pin driven by the LP core (`LP_IO`) in series (hardware AND gate) with `GPIO4` at the relay driver transistor.

#### `PROD-GAP-6` (LOW): Unmonitored Audible Alarm Buzzer Path (`GPIO1` `PA_CTL` + `NS4150B`)
- **Current Product Implementation**:
  - `main/ui_dashboard.c` drives the `NS4150B` Class-D speaker amplifier (`PA_CTL = GPIO1`, `PDM_P = GPIO7`, `PDM_N = GPIO8`).
- **Why This Matters for Certification**:
  - If the audible buzzer is claimed as part of the safety warning function (rather than a purely auxiliary QM indicator alongside the fail-safe relay), `GPIO1` (`PA_CTL`) has no `GPIO_MODE_INPUT_OUTPUT` pad readback verification, and startup `gpio_config` logs `W (2994) gpio: conflict found for GPIO[1]` because `bsp_feature_enable(BSP_FEATURE_SPEAKER)` re-initializes `GPIO1`.

---

### 2.3 Application Safety Data, NVS & Supply Voltage Gaps

#### `PROD-GAP-7` (HIGH): Application Safety State Variables (`s_tel`, `s_state`, `s_energized`) Lack Inverted-Copy Redundancy and Reside in Unmarched `.dram0.bss`
- **Current Product Implementation**:
  - In `main/app_controller.c`, `main/co2_sensor.c`, and `main/relay_actuator.c`, safety-critical state variables (`s_tel.state`, `s_tel.warning_threshold_ppm`, `s_tel.alarm_threshold_ppm`, `s_tel.recovery_threshold_ppm`, `s_state.eco2_ppm`, `s_energized`) are stored as single-copy `static` variables in `.dram0.bss`.
  - Worse, because ESP-BIST's `hd_ram_idf_span.ld.in` currently sets `_bist_hp_ram_start = _heap_start`, `.dram0.bss` lies **below `_bist_hp_ram_start`**!
- **Required Product Remediation**:
  1. Store critical application setpoints and state (`state`, `warning_threshold_ppm`, `alarm_threshold_ppm`, `recovery_threshold_ppm`, `s_energized`) as **redundant complementary pairs (`val` and `~val`)** or with a struct CRC-32 verified on every `app_controller_step()` cycle (IEC 60730-1 Class B data integrity pattern).
  2. When thresholds are persisted to NVS via ESP RainMaker (`PROP_FLAG_PERSIST`), validate the NVS-restored thresholds through `app_controller_set_thresholds()` at boot and store an application CRC in NVS so corrupted NVS flash sectors cannot load an out-of-bounds threshold.

#### `PROD-GAP-8` (MEDIUM): Supply Voltage / Brownout Plausibility Monitoring (IEC 60730-1 Table H.1 Component 8)
- **Current Product Implementation**:
  - Relies on ESP32-C5 hardware brownout detector (`CONFIG_ESP_BROWNOUT_DET=y`, default `~2.43 V` trip threshold).
  - However, a 3.3 V relay coil or the `BME690` `320 C` MOX heater requires `VCC_3V3 >= 3.0 V` for accurate gas heating and reliable relay pull-in. Between `2.45 V` and `2.95 V`, the MCU continues running above the hardware brownout reset threshold while the `BME690` heater under-heats or the relay coil drops out.
- **Required Product Remediation (`HARDWARE_IMPROVEMENTS.md` `HW-IMP-1`)**:
  - On `SCH-ESP-SensairShuttle-MainBoard-V1_0`, `GPIO6` (`ADC1_CH5`) is wired to `OPA_OUT` of the `LMV321` microphone pre-amp (`R5=56k` / `R9=8.2k` on `AUDIO_3V3`), making it unsuitable as a supply rail monitor. For V1.1 hardware (`HW-IMP-1`), add a dedicated `100k/100k` precision divider directly on `VCC_3V3` to an unused `ADC1` channel plus an external hardware window voltage supervisor IC on `ESP_EN`.

---

## 3. Summary Checklist of Product-Owned Remediations (`PROD-GAP-1` .. `PROD-GAP-8`)

| Product Gap ID | Priority | Status on V1.0 Dev Board | Target File(s) / Hardware | Remediation & Hardware Dependency |
| :--- | :---: | :---: | :--- | :--- |
| **`PROD-GAP-1`** | **CRITICAL** | **RESOLVED IN FIRMWARE** (`SR-12`) | `main/co2_sensor.c` | Replaced unbounded `i2c_bus` `portMAX_DELAY` mutex calls with direct `60 ms` bounded-timeout `i2c_master_transmit_receive(..., 60)` callbacks (`bme690_i2c_read_bounded` / `bme690_i2c_write_bounded`) and automatic retry on transient bus contention; physical bus split documented in `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-5`). |
| **`PROD-GAP-2`** | **HIGH** | **RESOLVED IN FIRMWARE** (`SR-14`) | `main/co2_sensor.c` | Tracked `s_initial_clean_baseline_ohm` and enforced a hard downward baseline drift floor (`>= 78%` of initial clean-air seed and `>= 15 kOhm` absolute floor) in `compute_eco2_and_iaq()`; dual-channel NDIR CO2 sensor header documented in `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-6`). |
| **`PROD-GAP-3`** | **HIGH** | **HARDWARE BLOCKED ON V1.0** (`HW-IMP-4`) | `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-4`) | Requires an external IEC 61810-3 forcibly guided relay and a second usable GPIO on `CN4` (on V1.0, `CN4` Pin 1 `EXT_IO2` / `GPIO5` is hardwired to `PWR_CTRL` `BSP_LCD_EN`). Deferred to V1.1 hardware (`HW-IMP-4`). |
| **`PROD-GAP-4`** | **MEDIUM** | **RESOLVED IN FIRMWARE** (`SR-13`) | `main/relay_actuator.c`, `main/Kconfig.projbuild` | Implemented periodic `15 us` dark-pulse stuck-high diagnostic (`relay_actuator_run_dark_pulse_test()` every `CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC=30` s while `GPIO4` is HIGH) to detect post-boot shorts between `GPIO4` and `3.3V VDD` directly on the MCU pad. |
| **`PROD-GAP-5`** | **MEDIUM** | **HARDWARE BLOCKED ON V1.0** (`HW-IMP-3`) | `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-3`) | Requires a hardware AND-gate on the relay driver stage combining HP `GPIO4` and an LP-core `LP_IO` enable pin (`HW-IMP-3`); `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=40` (`~1.0 s`) is retained on V1.0 to accommodate ESP-IDF's `~550 ms` priority-23 `esp_wifi_start()` RF calibration burst. |
| **`PROD-GAP-6`** | **LOW** | **RESOLVED IN FIRMWARE** (`SR-13`) | `main/ui_dashboard.c` | Configured `BSP_SPEAKER_EN` (`PA_CTL = GPIO1`) once via `gpio_set_direction(BSP_SPEAKER_EN, GPIO_MODE_INPUT_OUTPUT)` after `bsp_audio_codec_speaker_init()` and added physical pad readback verification in `buzzer_audio_task()`. |
| **`PROD-GAP-7`** | **HIGH** | **RESOLVED IN FIRMWARE** (`SR-11`) | `main/app_controller.c`/`.h`, `main/relay_actuator.c` | Added `app_safety_shadow_t` holding bitwise complements (`~val`) of `s_tel.state`, `s_tel.app_fault_mask`, and CO2 thresholds in `.dram0.bss` (plus `s_commanded_shadow` in `relay_actuator.c`), verified on every `app_controller_step()` cycle (`APP_FAULT_DATA_CORRUPTION`). |
| **`PROD-GAP-8`** | **MEDIUM** | **HARDWARE BLOCKED ON V1.0** (`HW-IMP-1`, `HW-IMP-2`) | `HARDWARE_IMPROVEMENTS.md` (`HW-IMP-1`, `HW-IMP-2`) | On V1.0 (`SCH-ESP-SensairShuttle-MainBoard-V1_0`), `GPIO6` (`ADC1_CH5`) is wired to `OPA_OUT` of the `LMV321` microphone pre-amp (`U1`) rather than a clean `VCC_3V3` divider. Deferred to V1.1 hardware (`HW-IMP-1` / `HW-IMP-2`). |
