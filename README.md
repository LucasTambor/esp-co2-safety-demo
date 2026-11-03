# Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo on ESP-SensairShuttle

An end-to-end tutorial and reference application demonstrating how to build an **IEC 60730-1 Annex H (Class B)** safety-supervised environmental sensing and fail-safe relay control system on the **ESP-SensairShuttle (`ESP32-C5`)** using the official [`espressif/esp-bist`](https://components.espressif.com/components/espressif/esp-bist) and [`espressif/bme690`](https://components.espressif.com/components/espressif/bme690) components from the ESP Component Registry.

---

## Part 1: Introduction & IEC 60730 Class B Architecture

### 1.1 Why IEC 60730 Class B Matters for Environmental & HVAC Controls

Industrial and commercial HVAC controllers, demand-controlled ventilation (DCV) dampers, and indoor air quality (IAQ) safety shutoffs rely on embedded microcontrollers to monitor CO2 concentration and actuate ventilation or cutoff relays. Under **IEC 60730-1 Annex H (Class B)**, the control software must prevent unsafe operation even in the presence of single-point hardware faults in the MCU or attached peripherals—such as stuck CPU registers, corrupted SRAM bits, bit-rot in Flash, stack overflows, shorted I/O pins, detached/unheated gas sensors, or a hung RTOS task on the main processor.

### 1.2 Dual-Core Asymmetric Safety Architecture on ESP32-C5

The **ESP32-C5** inside the **ESP-SensairShuttle** contains two independent RISC-V processors on a single die:
1. **HP-Core (High-Performance 32-bit RISC-V @ 240 MHz)**: Runs ESP-IDF and FreeRTOS (Quality Managed / QM environment), handling the ShuttleBoard-BME690 sensor driver, plausibility checks, control state machines, UI rendering, digital I/O readback checks, and the **ESP-BIST Host Diagnostic Agent (HDA)**.
2. **LP-Core (Low-Power 32-bit RISC-V Co-Processor)**: Runs bare-metal deterministic firmware in dedicated LP SRAM (`16 KB`), acting as the **ESP-BIST Safety Companion**.

```mermaid
flowchart TB
    subgraph SoC["ESP32-C5 (ESP-SensairShuttle)"]
        subgraph LPCore["LP-Core RISC-V (Safety Companion)"]
            LPBIST["Post-Boot & Runtime LP BIST<br/>CPU, CSR, March X/A, Abraham, Flash CRC, Stack"]
            LPCOMP["Host Diagnostics Companion<br/>Q&A Generator, Checkpoint Monitor, Audit Scheduler"]
            LPWDT["LP Watchdog Timer (50 ms)<br/>Hardware Fail-Safe SoC Reset"]
            LPBIST --> LPCOMP
            LPCOMP -->|"Feeds only when LP + HP healthy"| LPWDT
        end

        subgraph HPCore["HP-Core RISC-V @ 240 MHz (FreeRTOS / ESP-IDF)"]
            HDA["Host Diagnostic Agent (HDA)<br/>Q&A Responder + HP CPU/CSR/RAM Audits"]
            SUP["Application Supervision Loop<br/>Post-Boot Gate + Plausibility + Alive Checkpoints"]
            RELAY["Fail-Safe Relay Driver (GPIO4)<br/>GPIO_MODE_INPUT_OUTPUT + Pad Readback"]
            BME["ShuttleBoard-BME690 Driver (I2C 0x76)<br/>Non-Blocking 320C Heater + Plausibility"]
            SUP -->|"bist_hd_checkpoint_reached()"| HDA
            SUP -->|"Energize / Verify Pad Level"| RELAY
            BME -->|"eCO2 + Plausibility Status"| SUP
        end

        LPCOMP <-->|"PMU Software Mailbox + IRQ<br/>Tagged 4-Word Frames (0xB5)"| HDA
    end
```

### 1.3 What ESP-BIST & Application Diagnostics Verify

| Subsystem | Post-Boot Test | Runtime Periodic Test | IEC 60730-1 Clause |
| :--- | :--- | :--- | :--- |
| **LP CPU Registers** | `bist_cpu_regs_test()` (`x1`–`x31`) | `bist_cpu_regs_test()` | H.2.16.5 |
| **LP CSRs** | `bist_cpu_csr_regs_test()` | `bist_cpu_csr_regs_test()` | H.2.16.5 |
| **LP SRAM** | Full `March X` + Full `Abraham` | Windowed `March A` + `Abraham` (`64 words`) | H.2.19.6 |
| **LP Flash / Code** | `bist_flash_test()` (IEEE 802.3 CRC-32) | — | H.2.19.3.1 |
| **LP Stack** | `bist_cpu_stack_overflow_init()` | `bist_cpu_stack_overflow_check()` | H.2.19.6 |
| **HP CPU & CSRs** | — | `BIST_HD_AUDIT_CPU` & `BIST_HD_AUDIT_CSR` | H.2.16.5 |
| **HP Internal SRAM** | — | Windowed `BIST_HD_AUDIT_RAM` (`March A`) | H.2.19.6 |
| **HP Liveness & Timing** | `AGENT_READY` (`0xCAFECAFE`) Handshake | Keyed Q&A Challenge, IRQ Latency (`<= 5 ms`), Monotonic Checkpoints | H.2.18.10.4 |
| **Digital I/O (`GPIO4`)** | `relay_actuator_self_test()` (Stuck-High Check) | `relay_actuator_verify_readback()` (`GPIO_MODE_INPUT_OUTPUT` Pad Readback) | H.2.16.7 |
| **BME690 Sensor (`I2C`)** | `co2_sensor_init()` (`chip_id == 0x61`) | `co2_sensor_service()` (Heater Stability, Physical Range, Stuck-Sample Check) | H.2.16.7 / H.2.18 |

---

## Part 2: Hardware Setup & Fail-Safe Relay Wiring on ESP-SensairShuttle

### 2.1 Installing the ShuttleBoard-BME690 Daughterboard & `VDD_SENSOR` Jumper

1. **Shuttle Board Voltage Selection Header (`VDD_SENSOR`)**: Locate the 3-pin voltage selection jumper on the ESP-SensairShuttle mainboard and verify the jumper cap shorts the **`3.3V`** side (all official kit daughterboards operate at `3.3V`).
2. **ShuttleBoard-BME690 Socket (`9+7 Pin 1.27 mm Header`)**: Seat the **ShuttleBoard-BME690** sensor daughterboard into the 9+7 pin Shuttle connector on the back of the mainboard.

| Shuttle Signal | ESP32-C5 GPIO | Role in This Project |
| :--- | :---: | :--- |
| `SDI / SDA` | `GPIO2` | I2C Data (`CONFIG_CO2_I2C_SDA_GPIO=2`) |
| `SCK / SCL` | `GPIO3` | I2C Clock (`CONFIG_CO2_I2C_SCL_GPIO=3`) |
| `CS` (`BM_CS`) | `GPIO10` | Driven **HIGH (`1`)** to select the **I2C** interface on the BME690 |
| `SDO` (`BM_SDO`) | `GPIO9` | Driven **LOW (`0`)** during init to select primary I2C address **`0x76`** (`BME69X_I2C_ADDR_LOW`) |
| `VDD` / `VDDIO` | `VDD_SENSOR` (`3.3V`) | Sensor supply rail |

### 2.2 External Pin Interface on ESP-SensairShuttle

The **ESP-SensairShuttle v1.0** mainboard provides a 4-pin **External Pin Interface** header on the side of the board with the following pinout (from top to bottom):

| Pin | Signal | Notes |
| :---: | :--- | :--- |
| **1** | `GPIO5` | Reserved on-board for LCD power control (`BSP_LCD_EN` / `PWR_CTRL`); R14 is not populated by default. **Do not use for external relay.** |
| **2** | **`GPIO4`** | **Fail-Safe Relay Actuator Control Output (`CONFIG_CO2_RELAY_GPIO=4`)** |
| **3** | `VDD` (`3.3V`) | Logic supply for optocoupler / transistor relay driver stage |
| **4** | `GND` | Common Ground |

### 2.3 Fail-Safe Relay Wiring ("De-Energize to Trip")

In safety-critical industrial controls (IEC 60730 / IEC 61508), an actuator must never rely on active software intervention or active power to reach its safe state. Therefore, the relay is wired in a **Fail-Safe (De-Energized = Safe State)** configuration:

```mermaid
flowchart LR
    subgraph Shuttle["ESP-SensairShuttle (ESP32-C5)"]
        GPIO4["Pin 2: GPIO4<br/>(INPUT_OUTPUT + Pull-Down)"]
        VDD["Pin 3: VDD (3.3V)"]
        GND["Pin 4: GND"]
    end

    subgraph RelayMod["3.3V Relay Driver Module"]
        IN["IN (Active-HIGH Driver)"]
        VCC["VCC"]
        RGND["GND"]
        COIL["Relay Coil"]
        COM["COM Contact"]
        NO["NO (Normally Open) Contact"]
    end

    GPIO4 -->|"HIGH (3.3V) = Normal<br/>LOW (0V) / Hi-Z = Safe State"| IN
    VDD --> VCC
    GND --> RGND
    IN --> COIL
    COM ---|"CLOSED only when GPIO4 = HIGH"| NO
```

- **During Boot, Reset, Power Loss, or LP WDT Bite**: `GPIO4` is in high-impedance with an internal pull-down (or actively driven `LOW`). The relay coil is **de-energized**, and the **Normally Open (`NO`)** load contact remains **OPEN (Safe State)**.
- **During Normal Supervised Operation**: Only after the LP companion passes all Post-Boot BIST checks, `relay_actuator_self_test()` confirms `GPIO4` is not shorted high, `co2_sensor_init()` verifies the BME690 (`chip_id == 0x61`), and the initial runtime BIST + HP `CPU`/`CSR`/`RAM` catalog audits pass does the HP supervisor drive `GPIO4 = HIGH (1)`.
- **On Any Runtime Fault or High-CO2 Alarm**: The HP supervisor immediately drives `GPIO4 = LOW (0)` (`relay_actuator_force_safe_state()`). If the HP core hangs or fails an audit, the LP companion stops feeding the 50 ms LP WDT, resetting the SoC and dropping `GPIO4` back to `LOW` automatically.

---

## Part 3: Project Creation & Registry Component Integration

### 3.1 Prerequisites

- **ESP-IDF `v6.2`** installed and exported in your shell environment.
- **ESP-SensairShuttle** development board (`ESP32-C5-WROOM-1-N16R8`) with **ShuttleBoard-BME690** installed.

### 3.2 Project Layout (Iteration 3)

```text
esp-co2-safety-demo/
├── CMakeLists.txt
├── sdkconfig.defaults
├── JOURNAL.md
├── REQUIREMENTS.md
├── README.md
└── main/
    ├── CMakeLists.txt
    ├── Kconfig.projbuild
    ├── idf_component.yml
    ├── main.c
    ├── relay_actuator.c
    ├── relay_actuator.h
    ├── co2_sensor.c
    ├── co2_sensor.h
    └── ulp/
        ├── CMakeLists.txt
        └── main.c
```

### 3.3 Pulling `espressif/esp-bist` and `espressif/bme690` from the ESP Component Registry

In `main/idf_component.yml`, the project declares direct dependencies on `espressif/esp-bist` and `espressif/bme690` from `components.espressif.com`:

```yaml
dependencies:
  idf: "=6.2"
  espressif/esp-bist:
    version: "==2.0.0-rc.1"
  espressif/bme690:
    version: "^1.1.0"
```

When you run `idf.py reconfigure` or `idf.py build`, the IDF Component Manager automatically downloads `espressif/esp-bist`, `espressif/bme690`, and `espressif/i2c_bus` into `managed_components/`.

### 3.4 Configuring `sdkconfig.defaults`

`sdkconfig.defaults` enables the ESP32-C5 LP co-processor (`16,240 B` reserved memory), the LP-core BIST suite, and the Host Diagnostics supervision channels:

```ini
# Enable ULP LP-Core Safety Companion
CONFIG_ULP_COPROC_ENABLED=y
CONFIG_ULP_COPROC_TYPE_LP_CORE=y
CONFIG_ULP_COPROC_RESERVE_MEM=16240

# ESP-BIST Core Diagnostics (LP Companion)
CONFIG_ESP_BIST=y
CONFIG_ESP_BIST_CPU_REG_TEST=y
CONFIG_ESP_BIST_CPU_CSR_REG_TEST=y
CONFIG_ESP_BIST_STACK_TEST=y
CONFIG_ESP_BIST_MEMORY_RAM_TEST=y
CONFIG_ESP_BIST_RAM_PARTITION_SIZE=64
CONFIG_ESP_BIST_MEMORY_FLASH_TEST=y
CONFIG_ESP_BIST_WDT_TIMEOUT_US=50000

# ESP-BIST Host Diagnostics (LP Companion <-> HP Host Agent Supervision)
CONFIG_ESP_BIST_HOST_DIAGNOSTICS=y
CONFIG_ESP_BIST_HD_AUDIT_QA=y
CONFIG_ESP_BIST_HD_AUDIT_CHECKPOINT=y
# Sized to accommodate post-boot HP peripheral initialization (I2C, BME690, LCD)
CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=15
CONFIG_ESP_BIST_HD_AUDIT_IRQ_LATENCY=y
CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US=5000
CONFIG_ESP_BIST_HD_AUDIT=y
CONFIG_ESP_BIST_HD_AUDIT_CPU=y
CONFIG_ESP_BIST_HD_AUDIT_CSR=y
CONFIG_ESP_BIST_HD_AUDIT_RAM=y
```

### 3.5 Registering Sources & ULP Sub-Project in `main/CMakeLists.txt`

The HP `main/CMakeLists.txt` registers `main.c`, `relay_actuator.c`, and `co2_sensor.c` with `WHOLE_ARCHIVE` and attaches the LP companion subproject using `${ESP_BIST_LP_LINKER_LAYOUT}`:

```cmake
set(app_sources
    "main.c"
    "relay_actuator.c"
    "co2_sensor.c"
)

idf_component_register(SRCS ${app_sources}
                       INCLUDE_DIRS "."
                       REQUIRES ulp esp-bist esp_driver_gpio esp_timer bme690 i2c_bus
                       WHOLE_ARCHIVE)

ulp_add_project("ulp_co2_safety" "${CMAKE_CURRENT_LIST_DIR}/ulp/"
                LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}")
```

---

## Part 4: Step-by-Step Firmware Walkthrough

### Step 4.1: LP Safety Companion & HP Host Diagnostics Foundation

#### 4.1.1 LP Companion Build & Post-Build CRC Injection (`main/ulp/CMakeLists.txt`)

Inside `main/ulp/CMakeLists.txt`, the ULP subproject adds `${BIST_ROOT_DIR}/src/bist`, links against `bist_esp`, and calls `bist_add_crc_postbuild(${ULP_APP_NAME})`:

```cmake
# BIST library — BIST_ROOT_DIR is injected by esp-bist's project_include.cmake
add_subdirectory(${BIST_ROOT_DIR}/src/bist ${CMAKE_BINARY_DIR}/bist)

target_link_libraries(${ULP_APP_NAME} PUBLIC bist_esp)

bist_add_crc_postbuild(${ULP_APP_NAME})
```

During the build, `bist_add_crc_postbuild()` runs `calculate_crc32.py` on the linked ELF (`ulp_co2_safety.elf`) to patch the `.flash.text` and `.flash.rodata` CRC-32 values directly into `ulp_co2_safety.bin`.

#### 4.1.2 LP Companion Firmware (`main/ulp/main.c`)

The LP-core firmware initializes the companion via `bist_hd_companion_init()`, which:
1. Initializes the PMU software mailbox and waits for `BIST_HD_MSG_AGENT_READY` from the HP core.
2. Initializes the LP stack canary (`bist_cpu_stack_overflow_init()`).
3. Executes Post-Boot BIST (`CPU_REG`, `CPU_CSR`, `RAM_MARCH_X`, `RAM_ABRAHAM`, `FLASH_CRC`) and transmits the result mask (`BIST_HD_BIT_POSTBOOT`) to the HP host.
4. Arms the hardware LP Watchdog Timer (`lp_wdt_init(50000)`).

In its main loop, `bist_hd_companion_loop()` feeds the LP WDT, drains alive checkpoints, runs runtime LP BIST, sends `BIST_HD_MSG_LP_STATUS`, challenges the HP host (`BIST_HD_MSG_CHALLENGE`), and dispatches `BIST_HD_MSG_DIAG_REQ` audits (`CPU`, `CSR`, `RAM`).

---

### Step 4.2: Fail-Safe Relay Driver with Digital I/O Readback Diagnostics (`main/relay_actuator.c`)

Under **IEC 60730-1 Annex H (Clause H.2.16.7)**, digital output pins that control safety-related actuators must be verified to ensure the physical pin voltage matches the software's commanded state. If only `GPIO_MODE_OUTPUT` is used on ESP32-C5, `gpio_get_level()` always returns `0` because the input pad buffer is disabled.

In `main/relay_actuator.c`, we configure `GPIO4` (`CONFIG_CO2_RELAY_GPIO`) using **`GPIO_MODE_INPUT_OUTPUT`** with internal pull-down enabled:

```c
/* Drive output latch LOW before enabling output driver to prevent any boot glitch */
ESP_ERROR_CHECK(gpio_set_level(pin, 0));

gpio_config_t io_conf = {
    .pin_bit_mask = (1ULL << pin),
    /* INPUT_OUTPUT enables both the output driver and the input pad receiver
     * so gpio_get_level() reads the actual physical pad voltage (IEC 60730 H.2.16.7). */
    .mode = GPIO_MODE_INPUT_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_ENABLE,
    .intr_type = GPIO_INTR_DISABLE,
};
```

This enables three layers of protection:
1. **Glitch-Free Safe Boot (`relay_actuator_init`)**: Called on the very first line of `app_main()` before the LP companion is loaded. Pre-latches `GPIO4 = 0` so the relay stays de-energized throughout startup.
2. **Non-Chattering Post-Boot Self-Test (`relay_actuator_self_test`)**: Verifies that `gpio_get_level(GPIO_NUM_4) == 0` while commanded `LOW` (detecting any external short to `VDD`) without pulsing the relay coil `HIGH` during startup.
3. **Cycle-by-Cycle Runtime Pad Readback (`relay_actuator_verify_readback`)**: Executed on every supervision loop before `bist_hd_checkpoint_reached()`.

---

### Step 4.3: Plausibility-Checked Environmental Sensing with ShuttleBoard-BME690 (`main/co2_sensor.c`)

#### 4.3.1 Why the Sensor Driver Must Be Non-Blocking Under Host Diagnostics

In `forced mode`, the Bosch BME690 heats its metal-oxide (MOX) hotplate to **`320 C` for `100 ms`** plus `~30 ms` of temperature/pressure/humidity oversampling (`~140 ms` total measurement duration). Meanwhile, the LP Safety Companion executes `bist_hd_companion_loop()` every **`10 ms`** and enforces a strict checkpoint deadline (`CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=3`).

If the HP supervision loop blocked for `140 ms` waiting for the BME690 heater, the LP companion would detect a missed checkpoint deadline and reset the chip via the LP WDT!

To solve this cleanly, `main/co2_sensor.c` implements a **non-blocking two-phase state machine** (`co2_sensor_service()`):
- **`MEAS_PHASE_IDLE`**: When `CONFIG_CO2_SAMPLE_PERIOD_MS` (`1000 ms`) has elapsed, calls `bme69x_set_op_mode(BME69X_FORCED_MODE, &s_bme)` (~0.5 ms I2C transaction), records `s_phase_start_us = esp_timer_get_time()`, and transitions to `MEAS_PHASE_HEATING`.
- **`MEAS_PHASE_HEATING`**: On intermediate 10 ms supervision ticks while `(now_us - s_phase_start_us) < s_meas_wait_us`, returns `ESP_OK` immediately so `app_main()` can keep servicing `bist_hd_agent_wait_lp_status()` and `bist_hd_checkpoint_reached()`. Once the heating window completes, calls `bme69x_get_data()`, validates all plausibility checks, and updates `eco2_ppm`.

#### 4.3.2 IEC 60730 Sensor Plausibility Checks (`validate_sample_plausibility`)

Every acquired BME690 sample is checked against five fault conditions before being trusted:
1. **`CO2_SENSOR_FAULT_I2C_COMM`**: Verifies I2C bus ACK and `BME69X_NEW_DATA_MSK` bit in `data.status`.
2. **`CO2_SENSOR_FAULT_CHIP_ID`**: Verifies `s_bme.chip_id == 0x61` (`BME69X_CHIP_ID`) during initialization.
3. **`CO2_SENSOR_FAULT_GAS_VALID` & `CO2_SENSOR_FAULT_HEAT_STAB`**: Verifies `BME69X_GASM_VALID_MSK` (`0x20`) and `BME69X_HEAT_STAB_MSK` (`0x10`) in `data.status`, ensuring the MOX hotplate physically reached its `320 C` target temperature.
4. **`CO2_SENSOR_FAULT_RANGE`**: Verifies physical range limits (`-40..85 C`, `0..100 %RH`, `300..1100 hPa`, `500 Ohm..50 MOhm`).
5. **`CO2_SENSOR_FAULT_STUCK`**: Verifies that `T`, `RH`, `P`, and `Gas` do not remain bit-for-bit identical for `CONFIG_CO2_STUCK_SAMPLE_LIMIT` (`15`) consecutive samples.

#### 4.3.3 Humidity-Compensated eCO2 & IAQ Calculation (`compute_eco2_and_iaq`)

The BME690 MOX sensor responds to exhaled breath (moisture + reducing gases/VOCs co-emitted with human respiration) with a sharp drop in gas resistance (`Ohms`). `compute_eco2_and_iaq()` maintains an adaptive clean-air baseline (`gas_baseline_ohm`), applies temperature/humidity compensation around `25 C` / `40 %RH`, and maps the conductance ratio to equivalent CO2 (`400..5000 ppm`) and IAQ (`0..500`).

---

## Part 5: Building & Verifying (Iteration 3)

```bash
idf.py set-target esp32c5
idf.py build
idf.py flash monitor
```

Expected serial output on ESP-SensairShuttle:
- `Initialized fail-safe relay on GPIO4 (state=DE-ENERGIZED/LOW, readback=OK)`
- `Post-boot BIST: PASS` (`CPU_REG: PASS`, `CPU_CSR: PASS`, `RAM_MARCH_X: PASS`, `RAM_ABRAHAM: PASS`, `FLASH_CRC: PASS`)
- `Post-boot I/O self-test: PASS (GPIO4 verified LOW / de-energized)`
- `ShuttleBoard-BME690 initialized at I2C 0x76 (chip_id=0x61, meas_window=149 ms)`
- `HP Audits (CPU/CSR/RAM): PASS [CPU=PASS (0ms), CSR=PASS (0ms), RAM=PASS (20ms)]`
- `Fail-Safe Relay ENERGIZED (GPIO HIGH) - Normal Operation Permitted`
- Periodic `[BME690 #N] eCO2=400 ppm (IAQ=25) | T=26.45 C | RH=48.2 % | P=1012.3 hPa | Gas=124500 Ohm (base=124500) | plausibility: PASS (fault=0x00)`

---

## Part 6: Hands-On Verification & Fault-Injection Exercises

### Exercise 3: Actuator Digital I/O Readback Fault Test (IEC 60730 H.2.16.7)

To verify that the system detects an external wiring short on the relay actuator pin (`GPIO4`) and transitions to a fail-closed safe state:

1. Boot the ESP-SensairShuttle normally and confirm the serial monitor prints:
   ```text
   I (...) co2_safety: Fail-Safe Relay ENERGIZED (GPIO HIGH) - Normal Operation Permitted
   I (...) co2_safety: [Loop 50] Runtime BIST: PASS ... | Relay[GPIO4]=ENERGIZED (readback=1, relay_readback: PASS)
   ```
2. Using a jumper wire on the 4-pin **External Pin Interface** (with a current-limiting resistor such as `100–330 Ohm` or momentary tap to `GND`), pull **Pin 2 (`GPIO4`)** to **Pin 4 (`GND`)** while `GPIO4` is energized (`HIGH`).
3. **Expected Result**:
   - `relay_actuator_verify_readback()` reads `gpio_get_level(GPIO_NUM_4) == 0` while `commanded_energized == 1`.
   - The HP supervisor logs the I/O fault, forces `GPIO4 = LOW`, and withholds `bist_hd_checkpoint_reached()`, causing the LP Safety Companion to trigger an LP WDT reset within 3 loops (`~30 ms`).
