# Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo on ESP-SensairShuttle

An end-to-end tutorial and reference application demonstrating how to build an **IEC 60730-1 Annex H (Class B)** safety-supervised environmental sensing and fail-safe relay control system on the **ESP-SensairShuttle (`ESP32-C5`)** using the official [`espressif/esp-bist`](https://components.espressif.com/components/espressif/esp-bist) and [`espressif/bme690`](https://components.espressif.com/components/espressif/bme690) components from the ESP Component Registry.

---

## Part 1: Introduction & IEC 60730 Class B Architecture

### 1.1 Why IEC 60730 Class B Matters for Environmental & HVAC Controls

Industrial and commercial HVAC controllers, demand-controlled ventilation (DCV) dampers, and indoor air quality (IAQ) safety shutoffs rely on embedded microcontrollers to monitor CO2 concentration and actuate ventilation or cutoff relays. Under **IEC 60730-1 Annex H (Class B)**, the control software must prevent unsafe operation even in the presence of single-point hardware faults in the MCU or attached peripherals—such as stuck CPU registers, corrupted SRAM bits, bit-rot in Flash, stack overflows, shorted I/O pins, detached/unheated gas sensors, or a hung RTOS task on the main processor.

### 1.2 Dual-Core Asymmetric Safety Architecture & Domain Roles on ESP32-C5

The **ESP32-C5** inside the **ESP-SensairShuttle** contains two independent RISC-V processors on a single die, divided into three clear architectural roles:

1. **LP-Core Safety Companion (`bist_hd_companion` in `main/ulp/main.c`) — The Sole Safety Supervisor**:
   - Runs bare-metal deterministic firmware in dedicated LP SRAM (`16 KB`).
   - Executes self-tests (LP BIST), issues Q&A challenges and HP hardware catalog audits (`CPU`, `CSR`, `RAM`), verifies alive checkpoint deadlines, and **exclusively owns global safe-state decisions (`bist_hd_safe_state()` + 50 ms LP Watchdog Timer)**.
2. **HP-Core Host Diagnostic Agent (`bist_hd_agent`) — Background Collaborator**:
   - Runs as a high-priority FreeRTOS worker task (`priority 24`) inside `espressif/esp-bist`.
   - Answers Q&A challenges within the `10 ms` window (`<= 5 ms` IRQ latency budget), executes companion-triggered HP `CPU`, `CSR`, and `RAM` March-A audits, flushes pending alive checkpoints, and queues `LP_STATUS` frames.
3. **HP-Core Application Controller (`app_controller` in `main/app_controller.c`) — Supervised QM Entity**:
   - Runs the product control loop (ShuttleBoard-BME690 sensing, eCO2 hysteresis comparator, and `GPIO4` fail-safe relay control).
   - Evaluates application-level peripheral plausibility (`co2_sensor_service()` and `relay_actuator_verify_readback()`) and calls `bist_hd_checkpoint_reached()` **only** when peripheral checks pass.
   - Reads `LP_STATUS` and HDA audit records purely as **read-only telemetry** for serial logging and HMI display (it never duplicates or overrides the LP companion's safety judgment).

```mermaid
flowchart TB
    subgraph SoC["ESP32-C5 (ESP-SensairShuttle)"]
        subgraph LPCore["LP-Core RISC-V (Safety Companion / Supervisor)"]
            LPBIST["Post-Boot & Runtime LP BIST<br/>CPU, CSR, March X/A, Abraham, Flash CRC, Stack"]
            LPCOMP["Host Diagnostics Companion<br/>Q&A Generator, Checkpoint Monitor, Audit Scheduler"]
            LPWDT["LP Watchdog Timer (50 ms)<br/>Hardware Fail-Safe SoC Reset"]
            LPBIST --> LPCOMP
            LPCOMP -->|"Feeds only when LP + HP healthy"| LPWDT
        end

        subgraph HPCore["HP-Core RISC-V @ 240 MHz (QM Host OS - ESP-IDF)"]
            HDA["Host Diagnostic Agent (HDA)<br/>Q&A Responder + HP CPU/CSR/RAM Audits"]
            CTRL["Supervised Application Controller (app_controller)<br/>eCO2 Hysteresis + Peripheral Checks + Telemetry"]
            RELAY["Fail-Safe Relay Driver (GPIO4)<br/>GPIO_MODE_INPUT_OUTPUT + Pad Readback"]
            BME["ShuttleBoard-BME690 Driver (I2C 0x76)<br/>Non-Blocking 320C Heater + Plausibility"]
            BTN["User / Fault-Injection Button (GPIO28)<br/>Short=Ack Alarm | Hold 2.5s=Inject Hang"]
            CTRL -->|"bist_hd_checkpoint_reached()"| HDA
            HDA -->|"Read-Only Telemetry (LP_STATUS & Audits)"| CTRL
            CTRL -->|"Energize / Verify Pad Level"| RELAY
            BME -->|"eCO2 + Plausibility Status"| CTRL
            BTN -->|"Unlatch / Starve Checkpoints"| CTRL
        end

        LPCOMP <-->|"PMU Software Mailbox + IRQ<br/>Tagged 4-Word Frames (0xB5)"| HDA
    end
```

### 1.3 What ESP-BIST & Application Diagnostics Verify

| Subsystem | Post-Boot Test | Runtime Periodic Test | Owner / Judge | IEC 60730-1 Clause |
| :--- | :--- | :--- | :--- | :--- |
| **LP CPU Registers** | `bist_cpu_regs_test()` (`x1`–`x31`) | `bist_cpu_regs_test()` | LP Companion | H.2.16.5 |
| **LP CSRs** | `bist_cpu_csr_regs_test()` | `bist_cpu_csr_regs_test()` | LP Companion | H.2.16.5 |
| **LP SRAM** | Full `March X` + Full `Abraham` | Windowed `March A` + `Abraham` (`64 words`) | LP Companion | H.2.19.6 |
| **LP Flash / Code** | `bist_flash_test()` (IEEE 802.3 CRC-32) | — | LP Companion | H.2.19.3.1 |
| **LP Stack** | `bist_cpu_stack_overflow_init()` | `bist_cpu_stack_overflow_check()` | LP Companion | H.2.19.6 |
| **HP CPU & CSRs** | — | `BIST_HD_AUDIT_CPU` & `BIST_HD_AUDIT_CSR` (executed by HDA) | LP Companion | H.2.16.5 |
| **HP Internal SRAM** | — | Live HP DRAM `BIST_HD_AUDIT_RAM` (`March A` executed by HDA) | LP Companion | H.2.19.6 |
| **HP Liveness & Timing** | `AGENT_READY` (`0xCAFECAFE`) Handshake | Keyed Q&A Challenge, IRQ Latency (`<= 5 ms`), Monotonic Checkpoints | LP Companion | H.2.18.10.4 |
| **Digital I/O (`GPIO4`)** | `relay_actuator_self_test()` (Stuck-High Check) | `relay_actuator_verify_readback()` (`GPIO_MODE_INPUT_OUTPUT` Pad Readback) | `app_controller` (withholds ckpt on fault) | H.2.16.7 |
| **BME690 Sensor (`I2C`)** | `co2_sensor_init()` (`chip_id == 0x61`) | `co2_sensor_service()` (Heater Stability, Physical Range, Stuck-Sample Check) | `app_controller` (withholds ckpt on fault) | H.2.16.7 / H.2.18 |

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

---

## Part 3: Project Creation & Registry Component Integration

### 3.1 Prerequisites

- **ESP-IDF `v6.2`** installed and exported in your shell environment.
- **ESP-SensairShuttle** development board (`ESP32-C5-WROOM-1-N16R8`) with **ShuttleBoard-BME690** installed.

### 3.2 Project Layout (Iteration 4)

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
    ├── app_controller.c
    ├── app_controller.h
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

### 3.4 Configuring `sdkconfig.defaults`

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

```cmake
set(app_sources
    "main.c"
    "relay_actuator.c"
    "co2_sensor.c"
    "app_controller.c"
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

- **LP Companion (`main/ulp/main.c`)**: Runs `bist_hd_companion_init()` and `bist_hd_companion_loop()`. It is the **sole safety supervisor** in the system: it judges its own LP BIST results, challenges the HP Host Diagnostic Agent (`BIST_HD_MSG_CHALLENGE`), triggers HP catalog audits (`BIST_HD_MSG_DIAG_REQ` for `CPU`, `CSR`, `RAM`), verifies checkpoint deadlines, and owns `bist_hd_safe_state()` + the `50 ms` LP WDT.
- **Host Diagnostic Agent (`bist_hd_agent`)**: Started by `bist_hd_agent_start()`. Automatically services `CHALLENGE` and `DIAG_REQ` frames in a high-priority worker task (`priority 24`) and exposes `bist_hd_checkpoint_reached()`, `bist_hd_agent_wait_lp_status()`, and `bist_hd_agent_audit_get()` to the application controller.

---

### Step 4.2: Fail-Safe Relay Driver with Digital I/O Readback Diagnostics (`main/relay_actuator.c`)

Under **IEC 60730-1 Annex H (Clause H.2.16.7)**, digital output pins that control safety-related actuators must be verified to ensure the physical pin voltage matches the software's commanded state. In `main/relay_actuator.c`, we configure `GPIO4` (`CONFIG_CO2_RELAY_GPIO`) using **`GPIO_MODE_INPUT_OUTPUT`** with internal pull-down enabled so `gpio_get_level(GPIO_NUM_4)` reads the physical pad voltage while driving the output.

> **Hardware Pin-Mux Pitfall (`[ISS-010]`)**: On `ESP32-C5`, `LP_CORE_UART_DEFAULT_CONFIG()` defaults LP UART RX to `GPIO4` and TX to `GPIO5`. Calling `lp_core_uart_init()` with default pins switches `GPIO4` to `RTC_GPIO_MODE_INPUT_ONLY`, disconnecting the HP output driver! Therefore, `lp_uart_init()` sets `tx_io_num = GPIO_NUM_NC` and `rx_io_num = GPIO_NUM_NC` to preserve `GPIO4` (Relay) and `GPIO5` (`BSP_LCD_EN`) for the HP GPIO matrix.

---

### Step 4.3: Plausibility-Checked Environmental Sensing with ShuttleBoard-BME690 (`main/co2_sensor.c`)

`main/co2_sensor.c` implements a **non-blocking two-phase forced-mode state machine** (`MEAS_PHASE_IDLE` -> `MEAS_PHASE_HEATING` at `320 C` for `100 ms`) so measurement heating (`~142 ms`) never blocks the `10 ms` supervision loop. Every sample is checked against `CO2_SENSOR_FAULT_I2C_COMM`, `CO2_SENSOR_FAULT_CHIP_ID` (`0x61`), `CO2_SENSOR_FAULT_GAS_VALID`, `CO2_SENSOR_FAULT_HEAT_STAB`, `CO2_SENSOR_FAULT_RANGE`, and `CO2_SENSOR_FAULT_STUCK`.

---

### Step 4.4: Supervised Application Controller & Telemetry Collector (`main/app_controller.c`)

#### 4.4.1 Why `app_controller` Does Not Duplicate HDA / LP Companion Judgment

In the ESP-BIST Host Diagnostics architecture:
- The **LP Companion** owns global safety judgment for CPU, CSR, RAM, Flash, Q&A, and Checkpoints.
- The **Host Diagnostic Agent (HDA)** executes HP-side CPU/CSR/RAM audits and answers Q&A challenges.
- The **Application Controller (`app_controller.c`)** is the **supervised QM application**. It has three responsibilities:
  1. **Process Control (`evaluate_co2_control_logic`)**: Compares plausible `eCO2` readings against `CONFIG_CO2_WARNING_THRESHOLD_PPM` (`800 ppm`) and `CONFIG_CO2_ALARM_THRESHOLD_PPM` (`1000 ppm`) with `CONFIG_CO2_HYSTERESIS_PPM` (`150 ppm` -> recovery at `<= 850 ppm`) to control the `GPIO4` relay:
     - `APP_STATE_INIT`: Startup initialization (`GPIO4 = LOW`).
     - `APP_STATE_NORMAL` (`eCO2 < 800 ppm`): Relay energized (`GPIO4 = HIGH / CLOSED`).
     - `APP_STATE_WARNING` (`800 <= eCO2 < 1000 ppm`): Relay energized (`GPIO4 = HIGH / CLOSED`), warning active.
     - `APP_STATE_CO2_ALARM` (`eCO2 >= 1000 ppm`): Relay de-energized (`GPIO4 = LOW / OPEN`) until `eCO2 <= 850 ppm`.
  2. **Peripheral Plausibility & Alive Checkpoint Gating**: Checks `co2_sensor_service()` and `relay_actuator_verify_readback()`. Only when both peripheral checks pass (and no fault injection is active) does `app_controller_step()` call `bist_hd_checkpoint_reached()`. If a sensor or relay I/O fault occurs (`APP_STATE_PERIPH_FAULT`), `app_controller` immediately forces `GPIO4 = LOW` and **stops calling `bist_hd_checkpoint_reached()`**, allowing the LP Safety Companion to trigger an LP WDT hardware reset.
  3. **Read-Only Telemetry Collection (`app_telemetry_t`)**: Calls `bist_hd_agent_wait_lp_status()` and `bist_hd_agent_audit_get()` purely to populate `app_telemetry_t` (mailbox RX/CKPT counts, raw `LP_STATUS` hex masks, decoded LP BIST flags, and HP audit durations) for serial logging and the Iteration 5 LCD HMI.

---

## Part 5: Building & Verifying (Iteration 4)

```bash
idf.py set-target esp32c5
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Expected serial output on ESP-SensairShuttle:
```text
I (...) app_ctrl: === Post-Boot LP BIST Telemetry (8000005bh) ===
I (...) app_ctrl: Post-boot BIST: PASS
I (...) relay_io: Post-boot I/O self-test: PASS (GPIO4 verified LOW / de-energized)
I (...) co2_sensor: ShuttleBoard-BME690 initialized at I2C 0x76 (chip_id=0x61, meas_window=142 ms)
I (...) app_ctrl: Application Controller initialized -> State=NORMAL, Relay=ENERGIZED (Warning=800 ppm, Alarm=1000 ppm, Recovery<=850 ppm)
I (...) co2_safety: [Loop 10 | AppState=NORMAL | MBX=ACTIVE (RX=11 CKPT=10)] LP_BIST=PASS (40000067h) | HP_Audit=PASS [CPU=0ms CSR=0ms RAM=10ms] | Relay[GPIO4]=CLOSED/ENERGIZED (rdbk=1:OK)
I (...) co2_safety: [BME690 #1 | AppState=NORMAL] eCO2=400 ppm (Warn=800 Alarm=1000 Rec<=850) | IAQ=25 | T=29.30 C | RH=53.1 % | P=925.3 hPa | Gas=64200 Ohm (base=64200) | Relay=CLOSED(1) | plaus=PASS (fault=0x00)
```

---

## Part 6: Hands-On Verification & Fault-Injection Exercises

### Exercise 1: High-CO2 Process Alarm Trip & Hysteresis Recovery

1. Let the board run in clean air for `~5 seconds` so `eCO2=400 ppm`, `AppState=NORMAL`, and `Relay[GPIO4]=CLOSED/ENERGIZED (rdbk=1:OK)`.
2. Breathe gently onto the **ShuttleBoard-BME690** sensor on the back of the board.
3. **Expected Result**:
   - As MOX gas resistance drops and humidity rises, `eCO2` crosses `800 ppm` (`AppState=WARNING`) and then `>= 1000 ppm` (`AppState=CO2_ALARM`):
     ```text
     W (...) app_ctrl: HIGH CO2 ALARM TRIP: eCO2=1420 ppm >= 1000 ppm! Fail-safe relay DE-ENERGIZED (GPIO4=LOW)
     I (...) co2_safety: [Loop ... | AppState=CO2_ALARM | MBX=ACTIVE ...] Relay[GPIO4]=OPEN/SAFE (rdbk=0:OK)
     ```
   - Stop breathing on the sensor and allow fresh air to clear the sensor.
   - Notice the relay stays **OPEN (`GPIO4=LOW`)** while `eCO2` is between `1000 ppm` and `851 ppm` (hysteresis deadband).
   - Once `eCO2 <= 850 ppm`, the controller logs `CO2 ALARM CLEARED` and re-energizes `GPIO4=HIGH`.

---

### Exercise 2: Simulated QM Host Hang / Checkpoint Starvation (Button Long-Press)

To verify that the **LP Safety Companion** independently forces the system into a safe state if the HP FreeRTOS application stops making progress:

1. While the board is running in `AppState=NORMAL` (`Relay[GPIO4]=CLOSED/ENERGIZED`), **press and hold the `Boot` button (`GPIO28`) for `2.5 seconds`**.
2. **Expected Result**:
   - `poll_user_button()` triggers `app_controller_inject_hang_fault()`:
     ```text
     W (...) app_ctrl: ====================================================================
     W (...) app_ctrl:  FAULT INJECTION TRIGGERED: Withholding HP alive checkpoints!
     W (...) app_ctrl:  Relay placed in SAFE STATE (GPIO4=LOW). LP Safety Companion will
     W (...) app_ctrl:  detect checkpoint starvation and trigger an LP WDT reset (~375ms)
     W (...) app_ctrl: ====================================================================
     E (...) co2_safety: App peripheral fault active (app_fault_mask=0x0004, MBX=CKPT_WITHHELD). Checkpoints withheld; awaiting LP Companion WDT reset...
     ```
   - Although the HP FreeRTOS kernel and HDA Q&A responder are still alive, `app_controller` stops calling `bist_hd_checkpoint_reached()`.
   - Within `15` LP companion loops (`~375 ms`), the LP companion detects `s_checkpoint_miss_count > CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS`, enters `bist_hd_safe_state()`, stops feeding the `50 ms` LP WDT, and **resets the entire ESP32-C5 SoC** (`rst:0x10 (LP_WDT_SYS)`), rebooting cleanly back into Post-Boot BIST verification!

---

### Exercise 3: Actuator Digital I/O Readback Fault Test (IEC 60730 H.2.16.7)

1. Boot the ESP-SensairShuttle into `AppState=NORMAL` (`Relay[GPIO4]=CLOSED/ENERGIZED`).
2. Momentarily jumper **Pin 2 (`GPIO4`)** to **Pin 4 (`GND`)** on the 4-pin External Pin Interface.
3. **Expected Result**:
   - `relay_actuator_verify_readback()` detects `commanded=1, actual=0`, sets `APP_FAULT_RELAY_READBACK` (`0x0001`), forces `GPIO4=LOW`, and withholds checkpoints (`MBX=CKPT_WITHHELD`), causing the LP Safety Companion to reset the chip via the LP WDT.
