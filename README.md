# Industrial IEC 60730 Class B CO2 Safety Controller & Fail-Safe Relay on ESP-SensairShuttle

A reference application and reproduction guide demonstrating an **IEC 60730-1 Annex H (Class B)** safety-supervised environmental sensing, fail-safe relay control, swipeable 3-screen industrial HMI, and **ESP RainMaker IIoT Cloud** system on the **ESP-SensairShuttle (`ESP32-C5`)**.

The project uses the following components from the ESP Component Registry:
- [`espressif/esp-bist`](https://components.espressif.com/components/espressif/esp-bist): `v2.0.0-rc.2` (Built-In Self-Test library for Class B safety)
- [`espressif/esp-gsp`](https://components.espressif.com/components/espressif/esp-gsp): `^1.10.4` (Ahead-of-Time compiled embedded UI framework)
- [`espressif/bme690`](https://components.espressif.com/components/espressif/bme690): `^1.1.0` (Gas, pressure, temperature, and humidity sensor driver)
- [`espressif/esp_sensairshuttle`](https://components.espressif.com/components/espressif/esp_sensairshuttle): `^1.0.0` (Board Support Package for ESP-SensairShuttle)
- [`espressif/esp_rainmaker`](https://components.espressif.com/components/espressif/esp_rainmaker): `^1.17.0` (IIoT Cloud framework)
- [`espressif/rmaker_app_network`](https://components.espressif.com/components/espressif/rmaker_app_network): `^1.4.5` (Wi-Fi & BLE provisioning)
- **Bosch Sensortec BSEC (`components/bsec` CMake wrapper)**: `v3.3.0.0` (Official `BME690` IAQ fusion library downloaded at CMake configure time into gitignored `.cache/bsec/` and verified by SHA-256; subject to the [Bosch Sensortec Software License Agreement](https://www.bosch-sensortec.com/software-tools/software/bme688-and-bme690-software/), `CONFIG_CO2_BSEC_ACCEPT_LICENSE=y`)

> **Sensor Physics & Licensing Note (`eCO2` vs. Direct NDIR CO2):**
> 1. **VOC-Derived `eCO2` Proxy**: The `BME690` is a heated metal-oxide (MOX) volatile gas sensor. Bosch BSEC v3.3.0.0 computes `eCO2` (`BSEC_OUTPUT_CO2_EQUIVALENT`, in ppm) as a **VOC-based equivalent CO2 estimate** to exercise the Class B supervision architecture—it does not measure optical CO2 absorption directly. A real life-safety CO2 shutoff function must use a dedicated, calibrated NDIR/photoacoustic CO2 sensor sized for the required hazard response time.
> 2. **Bosch BSEC License**: This repository (`Apache-2.0`) does not redistribute Bosch Sensortec files. On first CMake configure, `components/bsec/CMakeLists.txt` downloads `bsec_v3-3-0-0.zip` directly from Bosch Sensortec into `.cache/bsec/` and verifies SHA-256 checksums when `CONFIG_CO2_BSEC_ACCEPT_LICENSE=y` is enabled. Review Bosch's license terms before using or redistributing compiled firmware.

---

## 1. System Architecture & Domain Roles

The **ESP32-C5** inside the **ESP-SensairShuttle** contains two independent RISC-V processors on a single die: a Low-Power core (LP-Core) and a High-Performance core (HP-Core). The software architecture establishes strict domain separation under the **ESP-BIST Host Diagnostics Asymmetric Trust Model**:

```mermaid
flowchart TB
    subgraph SoC["ESP32-C5 (ESP-SensairShuttle)"]
        subgraph LPCore["LP-Core RISC-V (Safety Supervisor / Bare-Metal ULP)"]
            LPBIST["Post-Boot & Runtime LP BIST<br/>CPU, CSR, March X/A, Flash CRC, Stack"]
            LPCOMP["Host Diagnostics Companion (bist_hd_companion)<br/>Q&A Generator, Checkpoint Monitor, Audit Scheduler"]
            LPWDT["LP Watchdog Timer (250 ms)<br/>Hardware Fail-Safe Reset"]
            LPBIST --> LPCOMP
            LPCOMP -->|"Feeds only when LP + HP healthy"| LPWDT
        end

        subgraph HPCore["HP-Core RISC-V @ 160/48 MHz DFS + Tickless WFI (FreeRTOS)"]
            HDA["Host Diagnostic Agent (bist_hd_agent, Priority 24)<br/>Q&A Responder + HP CPU/CSR/RAM Audits"]
            CTRL["Supervised Application Controller (app_controller, Priority 10)<br/>eCO2 Hysteresis + Peripheral Plausibility + Telemetry"]
            RELAY["Fail-Safe Relay Driver (GPIO4)<br/>GPIO_MODE_INPUT_OUTPUT + Pad Readback"]
            BME["ShuttleBoard-BME690 + Bosch BSEC v3.3.0.0<br/>Non-Blocking LP Mode (3s) + Plausibility"]
            BTN["User / Fault-Injection Button (GPIO28)<br/>ANYEDGE ISR: Short=Ack | Hold 2.5s=Inject Hang"]
            HMI["Industrial HMI Dashboard (ui_dashboard)<br/>240x284 ST7789 LCD + On-Demand I2S0 Buzzer"]
            IIOT["ESP RainMaker IIoT (iiot_rainmaker)<br/>Wi-Fi 6 / BLE mTLS Telemetry & Push Alerts"]
            LOG["System Event Log (event_log)<br/>Static RAM Ring + Background NVS Snapshot"]

            CTRL -->|"bist_hd_checkpoint_reached()"| HDA
            HDA -->|"Read-Only Telemetry (LP_STATUS & Audits)"| CTRL
            CTRL -->|"Energize / Verify Pad Level"| RELAY
            BME -->|"eCO2 + Plausibility Status"| CTRL
            BTN -->|"Acknowledge / Withhold Checkpoints"| CTRL
            CTRL -->|"app_telemetry_t"| HMI
            CTRL -->|"app_telemetry_t"| IIOT
            CTRL -->|"app_telemetry_t"| LOG
        end

        LPCOMP <-->|"PMU Mailbox + Interrupts<br/>Tagged 4-Word Frames"| HDA
    end
```

### Architectural Domain Separation

1. **LP-Core Safety Companion (`bist_hd_companion` in `main/ulp/main.c`) — Sole Safety Supervisor**:
   - Runs bare-metal deterministic firmware in dedicated LP SRAM (`16 KB`).
   - Executes self-tests (LP BIST), issues keyed Q&A challenges (`H.2.18.10.4`), triggers HP hardware catalog audits (`CPU`, `CSR`, `RAM`), and verifies alive checkpoint deadlines.
   - Exclusively owns global safe-state decisions (`bist_hd_safe_state()`). If any test fails or checkpoints are missed, the companion stops feeding the hardware LP Watchdog Timer (LP WDT, 250 ms), which triggers a hardware SoC reset.
2. **HP-Core Host Diagnostic Agent (`bist_hd_agent`) — Background Collaborator**:
   - Runs as a high-priority FreeRTOS task (`priority 24`) inside `esp-bist`.
   - Answers Q&A challenges within the IRQ latency budget (`<= 25 ms`), executes companion-triggered HP `CPU`, `CSR`, and `RAM` March-A audits, flushes pending alive checkpoints, and queues `LP_STATUS` frames.
3. **HP-Core Application Controller (`app_controller` in `main/app_controller.c`) — Supervised Entity**:
   - Runs the product control loop (`priority 10`): ShuttleBoard-BME690 sensing, eCO2 hysteresis comparator, and fail-safe relay actuation.
   - Evaluates application-level peripheral plausibility (`co2_sensor_service()` and `relay_actuator_verify_readback()`) and bitwise-inverted shadow data integrity in `.dram0.bss`.
   - Calls `bist_hd_checkpoint_reached()` **only** when all peripheral and data integrity checks pass.
   - Reads `LP_STATUS` and HDA audit records strictly as **read-only telemetry** (`app_telemetry_t`) for serial logging and HMI display.
4. **HP-Core Industrial HMI Dashboard (`ui_dashboard` + `main/ui/*`) — Non-Interfering Observer**:
   - Renders a 3-screen horizontal **ESP-GSP** `page_flow` (`scenes/main.json`, compiled ahead-of-time into `bundle.gspb`) on the 1.83" 240x284 ST7789P3 LCD (with CST816S capacitive touch) and on-demand I2S0 PDM buzzer:
     - **Screen 1 (Center Page)**: Live eCO2 process telemetry, BSEC3 calibration status bar (run-in timer and 0..3 accuracy level), relay contact and readback status, mailbox communication counters, and granular LP/HP BIST status badges.
     - **Screen 2 (Right Page, swipe left)**: Scannable ESP RainMaker BLE Provisioning QR Code (`qrcodegen` Canvas direct-draw) and live Wi-Fi 6 / Cloud connection status.
     - **Screen 3 (Left Page, swipe right)**: 32-entry recycled `list` recording timestamped lifecycle, alarm, and fault events.
   - Hands off `app_telemetry_t` wait-free (`< 5 us`) from `main_task` (`priority 10`) to a dedicated low-priority `hmi_worker` (`priority 3`, PSRAM stack) and places the single `240x20` `esp_display_present` SPI DMA draw stripe in `.dram0.safe_ram` (`s_safe_dma_pool`) outside the internal SRAM span marched by `BIST_HD_AUDIT_RAM`.
5. **HP-Core ESP RainMaker IIoT Agent (`iiot_rainmaker` in `main/iiot_rainmaker.c`) — Cloud Telemetry & Alerting**:
   - Connects over Wi-Fi 6 to the ESP RainMaker mTLS MQTT broker with buffers allocated in PSRAM.
   - Publishes telemetry (`eCO2`, `IAQ`, `Temperature`, `Humidity`, `Relay State`, `BIST Diagnostics`) and dispatches push alerts on warning, alarm, or peripheral fault.
   - Enforces read-only remote policy on relay state; threshold adjustments are validated and clamped against safety minimums.

---

## 2. IEC 60730-1 Class B Diagnostic Coverage

| Subsystem | Post-Boot Test | Runtime Periodic Test | Owner / Judge | IEC 60730-1 Clause |
| :--- | :--- | :--- | :--- | :--- |
| **LP CPU Registers** | `bist_cpu_regs_test()` (`x1`–`x31`) | `bist_cpu_regs_test()` | LP Companion | H.2.16.5 |
| **LP CSRs** | `bist_cpu_csr_regs_test()` | `bist_cpu_csr_regs_test()` | LP Companion | H.2.16.5 |
| **LP SRAM** | Full `March X` | Windowed `March A` (`64 words`) | LP Companion | H.2.19.6 |
| **LP Flash / Code** | `bist_flash_test()` (IEEE 802.3 CRC-32) | — | LP Companion | H.2.19.3.1 |
| **LP Stack** | `bist_cpu_stack_overflow_init()` | `bist_cpu_stack_overflow_check()` | LP Companion | H.2.19.6 |
| **HP CPU & CSRs** | — | `BIST_HD_AUDIT_CPU` & `BIST_HD_AUDIT_CSR` | LP Companion | H.2.16.5 |
| **HP Internal SRAM** | — | Full HP DRAM `BIST_HD_AUDIT_RAM` (`March A`) | LP Companion | H.2.19.6 |
| **HP Liveness & Timing** | `AGENT_READY` Handshake | Keyed Q&A Challenge, IRQ Latency (`<= 25 ms`), Checkpoints | LP Companion | H.2.18.10.4 |
| **Digital I/O (`GPIO4`, `GPIO1`)** | `relay_actuator_self_test()` (Stuck-High Check) | `relay_actuator_verify_readback()` (`GPIO_MODE_INPUT_OUTPUT` + `15 us` Dark-Pulse Test) | `app_controller` | H.2.16.7 / H.2.18.12 |
| **BME690 + BSEC3 (`I2C`)** | `co2_sensor_init()` (`chip_id == 0x61`, `bsec_init` + `bme690_iaq_33v_3s_4d`) | `co2_sensor_service()` (Heater, Range, Stuck-Sample, Spike Re-Read, BSEC3 Baseline Freeze, Bounded `60 ms` I2C) | `app_controller` | H.2.18.2.2 / H.2.18.13 |
| **Safety Data (`.dram0.bss`)** | `sync_safety_shadow()` (`~val` Init) | `verify_safety_shadow()` (Bitwise-Inverted Shadow Comparison Every Cycle) | `app_controller` | H.2.19.4.2 / H.2.18.15 |

---

## 3. Hardware Setup & Wiring

### 3.1 Board Configuration

1. **Jumper `VDD_SENSOR`**: Set the 3-pin selection jumper on the ESP-SensairShuttle mainboard to **`3.3V`**.
2. **ShuttleBoard-BME690**: Seat the daughterboard into the 9+7 pin Shuttle connector on the back of the board.
3. **1.83" ST7789P3 LCD Module**: Connect the LCD FPC cable to the mainboard display connector.

### 3.2 Pin Allocation Table

| Hardware Resource | ESP32-C5 Pin | Role in Project |
| :--- | :---: | :--- |
| `SDA` | `GPIO2` | Shared I2C Data (`CONFIG_CO2_I2C_SDA_GPIO=2`) |
| `SCL` | `GPIO3` | Shared I2C Clock (`CONFIG_CO2_I2C_SCL_GPIO=3`) |
| `BM_CS` | `GPIO10` | Driven HIGH (`1`) to select I2C mode on BME690 |
| `BM_SDO` | `GPIO9` | Driven LOW (`0`) to select I2C address `0x76` |
| **Relay Actuator Output** | **`GPIO4`** | **Fail-Safe Relay Coil Control (`GPIO_MODE_INPUT_OUTPUT`, pull-down)** |
| LCD Power Gate (`Q2`) | `GPIO5` | `BSP_LCD_EN` / `PWR_CTRL` (active-LOW gate for LCD & Audio 3.3V) |
| LCD 4-Line SPI | `GPIO23`–`26` | ST7789P3 Display (`MOSI=23`, `SCLK=24`, `CS=25`, `DC=26`) |
| Speaker Amplifier Enable | `GPIO1` | `NS4150B` Class-D PA Enable (`BSP_SPEAKER_EN`, pad readback verified) |
| Speaker PDM Audio | `GPIO7`, `GPIO8` | `I2S0` PDM differential TX (`PDM_P=7`, `PDM_N=8`, closed when idle) |
| Boot / User Button | `GPIO28` | Short press = Acknowledge alarm latch; Hold 2.5 s = Inject hang fault |

### 3.3 External Pin Header (CN4) & Fail-Safe Relay Wiring

The 4-pin **External Pin Interface** header on the edge of the board provides the following signals:

| Pin | Signal | Direction | Notes |
| :---: | :--- | :---: | :--- |
| **1** | `GPIO5` | Output | Reserved on-board for `BSP_LCD_EN` / `PWR_CTRL`. **Do not connect to external relay.** |
| **2** | **`GPIO4`** | **Output / Input** | **Fail-Safe Relay Actuator Control (`CONFIG_CO2_RELAY_GPIO=4`)** |
| **3** | `VDD` (`3.3V`) | Power Out | Logic supply for relay driver module / optocoupler |
| **4** | `GND` | Ground | Common Ground |

The relay operates in a **De-Energize to Trip** fail-safe configuration:

```mermaid
flowchart LR
    subgraph Shuttle["ESP-SensairShuttle (ESP32-C5)"]
        GPIO4["Header Pin 2: GPIO4<br/>(INPUT_OUTPUT + Pull-Down)"]
        VDD["Header Pin 3: VDD (3.3V)"]
        GND["Header Pin 4: GND"]
    end

    subgraph RelayModule["3.3V Active-HIGH Relay Module"]
        IN["IN (Driver Input)"]
        VCC["VCC"]
        RGND["GND"]
        COIL["Relay Coil"]
        COM["COM Contact"]
        NO["NO Contact (Load)"]
    end

    GPIO4 -->|"HIGH (3.3V) = Energized (Normal)<br/>LOW (0V) / Reset = De-energized (Safe)"| IN
    VDD --> VCC
    GND --> RGND
    IN --> COIL
    COM ---|"CLOSED only when GPIO4 = HIGH"| NO
```

- **Energized (Normal State)**: `GPIO4 = HIGH` (`3.3 V`). Relay coil is energized; `COM`–`NO` contacts are closed, powering the controlled HVAC load.
- **De-Energized (Safe State)**: `GPIO4 = LOW` (`0 V`) or high-impedance upon SoC reset / power loss. Relay coil de-energizes; `COM`–`NO` contacts open, isolating the load.

---

## 4. How to Reproduce the Project

### 4.1 Prerequisites

- **Host OS**: Linux, macOS, or Windows (WSL2).
- **ESP-IDF**: `v6.2` installed and exported in your shell.
- **Hardware**: ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8`) with ShuttleBoard-BME690 and 1.83" ST7789P3 LCD installed.

### 4.2 Component Dependencies (`main/idf_component.yml`)

The project dependencies are managed via the ESP Component Registry. The `esp-bist` component is pinned to `v2.0.0-rc.2`:

```yaml
dependencies:
  idf: "=6.2"
  espressif/esp-bist:
    version: "==2.0.0-rc.2"
    pre_release: true
  espressif/bme690:
    version: "^1.1.0"
  espressif/esp_sensairshuttle:
    version: "^1.0.0"
  espressif/esp-gsp:
    version: "^1.10.4"
  espressif/esp_rainmaker:
    version: "^1.17.0"
  espressif/rmaker_app_network:
    version: "^1.4.5"
```

### 4.3 Build, Flash & Monitor

```bash
# 1. Export the ESP-IDF environment
. $IDF_PATH/export.sh

# 2. Set the target to ESP32-C5
idf.py set-target esp32c5

# 3. Build the application and ULP safety companion
idf.py build

# 4. Flash to the board and open the serial monitor
idf.py -p /dev/ttyACM0 flash monitor
```

### 4.4 Expected Boot Log Output

Upon successful boot, the serial monitor confirms post-boot BIST execution, peripheral self-tests, and normal state entry:

```text
I (...) ui_dash: On-demand BSP Speaker buzzer task ready (I2S0 closed while idle)
I (...) ESP-SensairShuttle: Display initialized with resolution 240x284
I (...) ui_dash: 1.83" ST7789P3 LCD 3-screen ESP-GSP PageFlow initialized (240x284)
I (...) relay_io: Initialized fail-safe relay on GPIO4 (state=DE-ENERGIZED/LOW, readback=OK)
I (...) app_ctrl: === Post-Boot LP BIST Telemetry (8000001bh) ===
I (...) app_ctrl: Post-boot BIST: PASS
I (...) relay_io: Post-boot I/O self-test: PASS (GPIO4 verified LOW / de-energized)
I (...) co2_sensor: Bosch BSEC v3.3.0.0 initialized (inst=1392 B in PSRAM, profile=bme690_iaq_33v_3s_4d, inputs=8)
I (...) co2_sensor: ShuttleBoard-BME690 initialized at I2C 0x76 (chip_id=0x61, BSEC v3.3.0.0 BME690 LP 3s)
I (...) app_ctrl: Application Controller initialized -> State=NORMAL, Relay=ENERGIZED (Warning=800 ppm, Alarm=1000 ppm, Recovery<=850 ppm)
I (...) co2_safety: [Loop 10 | AppState=NORMAL | MBX=ACTIVE (RX=11 CKPT=10)] LP_BIST=PASS (40000027h) | HP_Audit=PASS [CPU=0ms CSR=0ms RAM=10ms] | Relay[GPIO4]=CLOSED/ENERGIZED (rdbk=1:OK)
I (...) co2_safety: [BME690+BSEC3 #1 | AppState=NORMAL] eCO2=500 ppm (Warn=800 Alarm=1000 Rec<=850) | IAQ=50 (acc=1) | TVOC=50 ppb | T=26.40 C | RH=51.2 % | P=925.5 hPa | Gas=84000 Ohm (comp=87096) | Relay=CLOSED(1) | plaus=PASS (fault=0x00)
```

---

## 5. System Operation & Verification

### 5.1 Process Control & Threshold Hysteresis

The application controller evaluates environmental data and drives the relay based on configurable thresholds:

- **Clean Air (`eCO2 < 800 ppm`)**: State is `NORMAL`. Top banner is green. Relay is energized (`GPIO4 = HIGH`, contacts closed). Buzzer is silent (`I2S0` closed).
- **Warning Threshold (`800 ppm <= eCO2 < 1000 ppm`)**: State is `WARNING`. Top banner turns amber (`CO2 WARNING`). Relay remains energized.
- **Alarm Threshold (`eCO2 >= 1000 ppm`)**: State is `CO2_ALARM`. Top banner turns red (`CO2 ALARM - TRIP`). Relay de-energizes immediately (`GPIO4 = LOW`, contacts open). Buzzer sounds `2.45 kHz` pulsed tone (`~185 ms ON / 185 ms OFF`).
- **Hysteresis Recovery (`eCO2 <= 850 ppm`)**: Automatically re-energizes relay and returns to `NORMAL` once concentration drops below the recovery threshold (`1000 - 150 = 850 ppm`). If manual latch is enabled, short-press `GPIO28` to acknowledge.

### 5.2 Bosch BSEC Calibration & Accuracy Stages

The BME690 relies on Bosch BSEC to model baseline resistance. The current calibration state is displayed on Screen 1 and reported in serial logs:

| Level | Badge | Status | Behavior / Action Required |
| :---: | :---: | :--- | :--- |
| **0** | `WARMUP` | Run-In / Stabilizing | Initial hotplate conditioning (~5 min). Readings held at 500 ppm. Keep sensor in clean air. |
| **1** | `CAL 1/3` | Low Accuracy (Learning) | Initial baseline established. Background model begins building. |
| **2** | `CAL 2/3` | Medium Accuracy (Trimming) | Ongoing auto-trimming to ambient air. |
| **3** | `CAL 3/3` | High Accuracy (Calibrated) | Fully calibrated. Reached after ~24–48 hours or exposure to clean and VOC-rich air. |

- **NVS Calibration Persistence**: Once accuracy reaches level 1 or higher, the 197-byte calibration state is saved to NVS (`bsec3/state`) every 6 hours (`CONFIG_CO2_BSEC_STATE_SAVE_MIN`). On reboot, calibration restores automatically without repeating the learning cycle.

### 5.3 Fault-Injection Verification

The system includes mechanisms to verify that safety supervisors detect and respond to faults:

1. **Host Hang / Checkpoint Starvation Test**:
   - Press and hold the **Boot Button (`GPIO28`) for 2.5 seconds**.
   - The application controller detects the long-press, enters `APP_STATE_PERIPH_FAULT`, de-energizes `GPIO4`, and stops calling `bist_hd_checkpoint_reached()`.
   - The LCD indicates `FAULT: HANG INJ` and `MBX:CKPT_WITHHELD`.
   - After 6 companion loops (`~810 ms`) without a checkpoint plus the 250 ms LP WDT timeout (`~1.06 s` total Fault Tolerant Time Interval), the LP Safety Companion withholds its watchdog feed.
   - The hardware LP WDT resets the SoC (`rst:0x10 (LP_WDT_SYS)`), rebooting back into Post-Boot BIST.
2. **Digital I/O Pad Readback Fault Test**:
   - Momentarily jumper **Pin 2 (`GPIO4`)** to **Pin 4 (`GND`)** while the relay is commanded energized.
   - `relay_actuator_verify_readback()` detects `commanded=1, actual=0`.
   - The controller trips `APP_FAULT_RELAY_READBACK`, forces `GPIO4 = LOW`, sounds the rapid siren (`~93 ms ON / 90 ms OFF`), and withholds checkpoints until LP WDT reset.
3. **Runtime Dark-Pulse Stuck-High Test**:
   - While `GPIO4` is energized (`HIGH`), a 15 microsecond LOW pulse is executed every 30 seconds inside a critical section.
   - Because 15 us is far shorter than mechanical relay release time (3–10 ms), contacts do not chatter.
   - If an external short to 3.3V holds the pad HIGH during the pulse, a stuck-high fault is declared and safe state is triggered.

### 5.4 Industrial HMI Navigation

| Screen 1: Main Safety Dashboard | Screen 2: ESP RainMaker BLE QR |
| :---: | :---: |
| ![Screen 1 - Main Safety Dashboard](docs/images/screen1_safety_dashboard.png) | ![Screen 2 - ESP RainMaker BLE QR](docs/images/screen2_rainmaker_qr.png) |
| **Screen 3: System Event Log** | **Screen 3: Cleared Event Log** |
| ![Screen 3 - System Event Log](docs/images/screen3_system_log.png) | ![Screen 3 - Cleared Event Log](docs/images/screen3_system_log_cleared.png) |

- **Screen 1 (Center)**: Real-time safety dashboard. Shows state banner, large 28-pt eCO2 readout, BSEC3 calibration status bar (live run-in timer, accuracy level 0..3, and history window), relay contact status, I/O pad readback indicator, mailbox counters, and 8 green/red BIST badges (5 LP-Core tests + 3 HP-Core host audits).
- **Screen 2 (Swipe Left)**: ESP RainMaker BLE provisioning tile. Displays a high-contrast QR code (`qrcodegen` on ESP-GSP Canvas), BLE service name (`PROV_xxxxxx`), Proof-of-Possession (PoP), and cloud connection status.
- **Screen 3 (Swipe Right)**: System event log. Displays a scrollable recycled `list` of the 32 most recent timestamped system events (boots, alarms, clears, acknowledgements, parameter updates, and fault records) with a "Clear Log" button.
- **PC Simulator Preview (`pc/` & `scripts/preview_ui.sh`)**: Run `./scripts/preview_ui.sh --browser` for live interactive `240x284` WebUI preview or `./scripts/preview_ui.sh --screenshots` for automated headless PNG verification across all 3 pages.

### 5.5 ESP RainMaker Cloud Integration

- **Provisioning**: Scan the Screen 2 QR code using the official ESP RainMaker app (iOS or Android) via Bluetooth LE.
- **Assisted Claiming**: Automatically registers the device certificate upon Wi-Fi association.
- **Telemetry & Push Alerts**: Publishes live `eCO2`, `IAQ`, `Temperature`, `Humidity`, and `Relay State` to the mobile dashboard. Sends push alerts on state transitions.
- **Safety Boundaries**: The relay state is strictly read-only from the cloud. Remote threshold slider updates are clamped to ensure `warning_threshold + 150 <= alarm_threshold`.

---

## 6. Power Management & Freedom From Interference (FFI)

The application supports low-power operation from a compact 200 mAh LiPo battery while adhering to **IEC 60730-1 Clause H.11.12.7 (Freedom From Interference)**:

- **Dynamic Frequency Scaling (DFS)**: Automatically scales HP core frequency between 160 MHz active and 48 MHz XTAL idle (`CONFIG_PM_ENABLE=y`, `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y`). Light sleep is disabled (`light_sleep_enable = false`) to keep locked PMP CSRs and GPIO output latches live without DRAM save/restore overhead.
- **Supervision Cadence**: LP Companion loop interval is configured to `RUNTIME_INTERVAL_US = 120000` (`~135 ms` total loop period). This reduces HP RAM March-A CPU duty while remaining incommensurate with 102.4 ms Wi-Fi DTIM beacon intervals.
- **Non-Blocking BSEC3 LP Sensing**: Bosch BSEC v3.3.0.0 (`bme690_iaq_33v_3s_4d`, instance & work buffer in PSRAM) drives the BME690 in non-blocking forced LP mode (`0.333 Hz` / `3000 ms` cadence, `100 ms` steady-state heater duty) without stalling the supervised main loop, persisting CRC-32-verified calibration state in a priority-2 background NVS worker.
- **Display Idle Sleep**: After 20 seconds of inactivity in `NORMAL` state, ESP-GSP rendering and CST816S I2C polling are quiesced (`esp_gsp_esp_lcd_pause()`) and a blackout frame is applied. If a capacitive touch controller shares `I2C_NUM_0`, the 3.3V rail is held active to avoid unpowered touch controller brownout on the shared sensor bus. The panel wakes immediately (`esp_gsp_esp_lcd_resume_paused()`) upon button press or alarm entry.
- **On-Demand Audio Codec**: The I2S0 PDM audio channel and `NS4150B` amplifier (`GPIO1`) remain closed when idle, releasing APB frequency locks and halting DMA activity until an alarm occurs.
- **Wi-Fi 6 Modem Sleep**: Operates in `WIFI_PS_MIN_MODEM` with a 14 dBm maximum TX power cap (`< 1C` current on a 200 mAh cell) and a 3-minute BLE provisioning timeout.

---

## 7. Project Layout

```text
esp-co2-safety-demo/
├── CMakeLists.txt                 # Top-level project build configuration
├── partitions.csv                 # 8 MB partition table (OTA, NVS, RainMaker)
├── sdkconfig.defaults             # Default Kconfig settings (PSRAM, DFS, BIST, ULP)
├── REQUIREMENTS.md                # Normative safety requirements (SR-1..SR-14)
├── ESP_BIST_IMPROVEMENTS.md       # Upstream library improvement proposals
├── HARDWARE_IMPROVEMENTS.md       # Board schematic improvement recommendations
├── SAFETY_GAPS_REPORT.md          # Product-level Class B gap analysis
├── README.md                      # This reproduction guide and architecture manual
├── docs/images/                   # 240x284 HMI demo screen captures
├── scenes/
│   ├── main.json                  # Declarative 240x284 3-screen ESP-GSP scene
│   └── assets/                    # Montserrat-Medium.ttf & QR Canvas placeholder
├── pc/                            # Native ESP-GSP sim_bridge C backend & scenarios
├── scripts/preview_ui.sh          # Browser WebUI & headless PNG capture helper
├── components/bsec/               # Apache-2.0 CMake fetch/SHA-256 wrapper for Bosch BSEC v3.3.0.0
└── main/
    ├── CMakeLists.txt             # Component registration, GSP bundle & ULP hook
    ├── Kconfig.projbuild          # Application threshold and GPIO options
    ├── idf_component.yml          # Registry dependencies (esp-bist, esp-gsp)
    ├── main.c                     # System entry point and top-level lifecycle
    ├── app_controller.c           # Supervised QM application controller
    ├── app_controller.h           # Application state and telemetry declarations
    ├── co2_sensor.c               # Non-blocking ShuttleBoard-BME690 + Bosch BSEC3 driver
    ├── co2_sensor.h               # Sensor interface and plausibility definitions
    ├── relay_actuator.c           # Fail-safe relay driver and pad readback diagnostics
    ├── relay_actuator.h           # Relay actuator API
    ├── ui_dashboard.c             # Asynchronous QM hmi_worker, sleep & buzzer task
    ├── ui_dashboard.h             # HMI interface declarations
    ├── ui/
    │   ├── display_hal.{c,h}      # ST7789P3 esp_display_present & CST816S HAL
    │   ├── ui_core.{c,h}          # Portable ESP-GSP setters, list binder & QR draw
    │   └── qrcodegen.{c,h}        # Portable ISO/IEC 18004 QR matrix encoder
    ├── iiot_rainmaker.c           # ESP RainMaker cloud reporting and BLE provisioning
    ├── iiot_rainmaker.h           # IIoT module interface
    ├── event_log.c                # Static RAM ring and NVS event logger
    ├── event_log.h                # Event log API
    └── ulp/
        ├── CMakeLists.txt         # ULP sub-project build configuration
        └── main.c                 # LP-Core safety companion firmware
```
