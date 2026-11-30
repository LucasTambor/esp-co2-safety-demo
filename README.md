# Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo on ESP-SensairShuttle

An end-to-end developer tutorial and reference application demonstrating how to build an **IEC 60730-1 Annex H (Class B)** safety-supervised environmental sensing, fail-safe relay control, swipeable 2-screen industrial HMI, and **ESP RainMaker IIoT Cloud** system on the **ESP-SensairShuttle (`ESP32-C5`)** using the official [`espressif/esp-bist`](https://components.espressif.com/components/espressif/esp-bist), [`espressif/bme690`](https://components.espressif.com/components/espressif/bme690), [`espressif/esp_sensairshuttle`](https://components.espressif.com/components/espressif/esp_sensairshuttle), and [`espressif/esp_rainmaker`](https://components.espressif.com/components/espressif/esp_rainmaker) components from the ESP Component Registry.

---

## Part 1: Introduction & IEC 60730 Class B Architecture

### 1.1 Why IEC 60730 Class B Matters for Environmental & HVAC Controls

Industrial and commercial HVAC controllers, demand-controlled ventilation (DCV) dampers, and indoor air quality (IAQ) safety shutoffs rely on embedded microcontrollers to monitor CO2 concentration and actuate ventilation or cutoff relays. Under **IEC 60730-1 Annex H (Class B)**, the control software must prevent unsafe operation even in the presence of single-point hardware faults in the MCU or attached peripherals—such as stuck CPU registers, corrupted SRAM bits, bit-rot in Flash, stack overflows, shorted I/O pins, detached/unheated gas sensors, or a hung RTOS task on the main processor.

### 1.2 Dual-Core Asymmetric Safety Architecture & Domain Roles on ESP32-C5

The **ESP32-C5** inside the **ESP-SensairShuttle** contains two independent RISC-V processors on a single die, divided into four clear architectural roles:

1. **LP-Core Safety Companion (`bist_hd_companion` in `main/ulp/main.c`) — The Sole Safety Supervisor**:
   - Runs bare-metal deterministic firmware in dedicated LP SRAM (`16 KB`).
   - Executes self-tests (LP BIST), issues Q&A challenges and HP hardware catalog audits (`CPU`, `CSR`, `RAM`), verifies alive checkpoint deadlines, and **exclusively owns global safe-state decisions (`bist_hd_safe_state()` + 50 ms LP Watchdog Timer)**.
2. **HP-Core Host Diagnostic Agent (`bist_hd_agent`) — Background Collaborator**:
   - Runs as a high-priority FreeRTOS worker task (`priority 24`) inside `espressif/esp-bist`.
   - Answers Q&A challenges within the `10 ms` window (`<= 5 ms` IRQ latency budget), executes companion-triggered HP `CPU`, `CSR`, and `RAM` March-A audits, flushes pending alive checkpoints, and queues `LP_STATUS` frames.
3. **HP-Core Application Controller (`app_controller` in `main/app_controller.c`) — Supervised QM Entity**:
   - Runs the product control loop (ShuttleBoard-BME690 sensing, eCO2 hysteresis comparator, and `GPIO4` fail-safe relay control).
   - Evaluates application-level peripheral plausibility (`co2_sensor_service()` and `relay_actuator_verify_readback()`) and calls `bist_hd_checkpoint_reached()` **only** when peripheral checks pass.
   - Reads `LP_STATUS` and HDA audit records purely as **read-only telemetry** (`app_telemetry_t`) for serial logging and HMI display.
4. **HP-Core Industrial HMI Dashboard (`ui_dashboard` in `main/ui_dashboard.c`) — Non-Interfering Observer**:
   - Renders a **3-screen horizontal `lv_tileview`** on the **1.83" 240x284 ST7789P3 LCD** (with CST816S capacitive touch swiping) and **On-Demand I2S0 PDM Speaker Buzzer**:
     - **Screen 1 (Main Tile)**: Live eCO2 process data, relay contact & readback status, LP<->HP mailbox communication counters, and individual per-test LP/HP BIST status badges.
     - **Screen 2 (Slide Left)**: Scannable **ESP RainMaker BLE Provisioning QR Code (`lv_qrcode`)** and live Wi-Fi 6 / Cloud MQTT connection status.
   - Allocates LVGL draw buffers in external **8 MB PSRAM** (`buff_spiram = true`) so SPI DMA never collides with live HP internal SRAM March-A (`BIST_HD_AUDIT_RAM`).
5. **HP-Core ESP RainMaker IIoT Agent (`iiot_rainmaker` in `main/iiot_rainmaker.c`) — Safety-Clamped Cloud Telemetry & Alerting**:
   - Connects over **Wi-Fi 6** to the ESP RainMaker mTLS MQTT broker (with Wi-Fi/LWIP and mbedTLS buffers allocated in PSRAM via `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y` and `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y`).
   - Publishes time-series telemetry (`eCO2`, `IAQ`, `Temperature`, `Humidity`, `Relay State`, `BIST Diagnostics`), raises instant mobile push notifications (`esp_rmaker_raise_alert()`) on `WARNING`, `CO2_ALARM`, or `PERIPH_FAULT`, and enforces strict safety boundaries on remote commands (read-only relay state, conditional alarm unlatch, and hysteresis-clamped threshold sliders).

```mermaid
flowchart TB
    subgraph SoC["ESP32-C5 (ESP-SensairShuttle)"]
        subgraph LPCore["LP-Core RISC-V (Safety Companion / Supervisor)"]
            LPBIST["Post-Boot & Runtime LP BIST<br/>CPU, CSR, March X/A, Abraham, Flash CRC, Stack"]
            LPCOMP["Host Diagnostics Companion<br/>Q&A Generator, Checkpoint Monitor, Audit Scheduler"]
            LPWDT["LP Watchdog Timer (250 ms)<br/>Hardware Fail-Safe SoC Reset"]
            LPBIST --> LPCOMP
            LPCOMP -->|"Feeds only when LP + HP healthy"| LPWDT
        end

        subgraph HPCore["HP-Core RISC-V @ 160/48 MHz DFS + Tickless WFI (ESP-IDF)"]
            HDA["Host Diagnostic Agent (HDA)<br/>Q&A Responder + HP CPU/CSR/RAM Audits"]
            CTRL["Supervised Application Controller (app_controller)<br/>eCO2 Hysteresis + Peripheral Checks + Telemetry"]
            RELAY["Fail-Safe Relay Driver (GPIO4)<br/>GPIO_MODE_INPUT_OUTPUT + Pad Readback"]
            BME["ShuttleBoard-BME690 Driver (I2C 0x76)<br/>Adaptive 3s/1s 320C Heater + Plausibility"]
            BTN["User / Fault-Injection Button (GPIO28)<br/>ANYEDGE ISR: Short=Ack | Hold 2.5s=Inject Hang"]
            HMI["Industrial HMI (ui_dashboard)<br/>240x284 ST7789 LCD + On-Demand I2S0 Buzzer"]
            CTRL -->|"bist_hd_checkpoint_reached()"| HDA
            HDA -->|"Read-Only Telemetry (LP_STATUS & Audits)"| CTRL
            CTRL -->|"Energize / Verify Pad Level"| RELAY
            BME -->|"eCO2 + Plausibility Status"| CTRL
            BTN -->|"Unlatch / Starve Checkpoints"| CTRL
            CTRL -->|"app_telemetry_t"| HMI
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
| **Digital I/O (`GPIO4`, `GPIO1`)** | `relay_actuator_self_test()` (Stuck-High Check) | `relay_actuator_verify_readback()` (`GPIO_MODE_INPUT_OUTPUT` Pad Readback + `15 us` Dark-Pulse Stuck-High Test + `PA_CTL` `GPIO1` Readback) | `app_controller` (withholds ckpt on fault) | H.2.16.7 / H.2.18.12 |
| **BME690 Sensor (`I2C`)** | `co2_sensor_init()` (`chip_id == 0x61`, `60 ms` bounded I2C) | `co2_sensor_service()` (Heater Stability, Physical Range, Stuck-Sample, `>= 78%` Clean-Air Baseline Floor, Bounded `60 ms` I2C + Retry) | `app_controller` (withholds ckpt on fault) | H.2.18.2.2 / H.2.18.13 |
| **Safety Data (`.dram0.bss`)** | `sync_safety_shadow()` (Complementary `~val` Init) | `verify_safety_shadow_integrity()` (Bitwise-Inverted Shadow Comparison of State, Fault Mask & Thresholds Every Cycle) | `app_controller` (withholds ckpt on fault) | H.2.19.4.2 / H.2.18.15 |

---

## Part 2: Hardware Setup & Fail-Safe Relay Wiring on ESP-SensairShuttle

### 2.1 Installing the ShuttleBoard-BME690 Daughterboard, LCD & `VDD_SENSOR` Jumper

1. **Shuttle Board Voltage Selection Header (`VDD_SENSOR`)**: Locate the 3-pin voltage selection jumper on the ESP-SensairShuttle mainboard and verify the jumper cap shorts the **`3.3V`** side.
2. **ShuttleBoard-BME690 Socket (`9+7 Pin 1.27 mm Header`)**: Seat the **ShuttleBoard-BME690** sensor daughterboard into the 9+7 pin Shuttle connector on the back of the mainboard.
3. **1.83" ST7789P3 LCD Screen (`240x284`)**: Connect the companion 1.83" LCD module to the mainboard LCD FPC connector (`SPI2_HOST`: `DATA0=GPIO23`, `PCLK=GPIO24`, `CS=GPIO25`, `DC=GPIO26`, `EN=GPIO5`).

| Hardware Resource | ESP32-C5 GPIO | Role in This Project |
| :--- | :---: | :--- |
| `SDI / SDA` | `GPIO2` | I2C Data (`CONFIG_CO2_I2C_SDA_GPIO=2`) |
| `SCK / SCL` | `GPIO3` | I2C Clock (`CONFIG_CO2_I2C_SCL_GPIO=3`) |
| `CS` (`BM_CS`) | `GPIO10` | Driven **HIGH (`1`)** to select the **I2C** interface on the BME690 |
| `SDO` (`BM_SDO`) | `GPIO9` | Driven **LOW (`0`)** during init to select primary I2C address **`0x76`** (`BME69X_I2C_ADDR_LOW`) |
| **External Relay Output** | **`GPIO4`** | **Fail-Safe Relay Coil Control (`CONFIG_CO2_RELAY_GPIO=4`, `GPIO_MODE_INPUT_OUTPUT`)** |
| **LCD Power Enable** | `GPIO5` | `BSP_LCD_EN` (`PWR_CTRL`) — reserved for 1.83" LCD |
| **LCD 4-Line SPI** | `GPIO23`–`26` | ST7789P3 Display (`MOSI=23`, `SCLK=24`, `CS=25`, `DC=26`) |
| **Speaker PA Enable** | `GPIO1` | `NS4150B` Class-D Amplifier Enable (`BSP_SPEAKER_EN`, `GPIO_MODE_INPUT_OUTPUT`) |
| **Boot / User Button** | `GPIO28` | Active-LOW button (`Short press = Ack Alarm`, `Hold 2.5s = Fault Injection`) |

### 2.2 External Pin Interface on ESP-SensairShuttle

The **ESP-SensairShuttle v1.0** mainboard provides a 4-pin **External Pin Interface** header on the side of the board with the following pinout (from top to bottom):

| Pin | Signal | Notes |
| :---: | :--- | :--- |
| **1** | `GPIO5` | Reserved on-board for LCD power control (`BSP_LCD_EN` / `PWR_CTRL`). **Do not use for external relay.** |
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

### 2.4 200 mAh Battery & FFI-Compliant Low-Power Architecture

When operating from a compact **`200 mAh` LiPo cell** (`CN8` `VBAT_IN`), every power-saving mechanism strictly complies with **IEC 60730-1 Clause H.11.12.7 Freedom From Interference (FFI)**:

- **External `GPIO4` Actuator Driver Guidance (`< 1 uA` Gate Load)**: When running on the `200 mAh` battery, `GPIO4` should drive a high-impedance logic-level MOSFET gate or solid-state relay stage (powered from the controlled HVAC/mains rail rather than drawing `50–80 mA` mechanical coil current from `Pin 3: VDD_3V3`).
- **FFI-Safe Dynamic Frequency Scaling + Tickless `WFI` (`light_sleep_enable = false`)**: Scales the HP RISC-V core between `160 MHz` active and `48 MHz` XTAL idle (`PLL` disabled, FreeRTOS `100 Hz` OS ticks suppressed via `CONFIG_PM_TICKLESS_IDLE_WAITI=y`) without powering down the CPU (`CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=n`), keeping locked silicon PMP CSRs, `GPIO4` output latches, and `< 2 us` `PMU_LP_TRIGGER_HP` mailbox wakeups deterministic.
- **Right-Sized Supervision & Adaptive `BME690` Cadence**: `RUNTIME_INTERVAL_US = 120000` (`~135 ms` loop, `250 ms` `LP_WDT`, `6` checkpoint loops = `~1.06 s` FTTI) cuts HP `BIST_HD_AUDIT_RAM` CPU load by `~5.4x` while staying incommensurate with `102.4 ms` Wi-Fi DTIM beacons; `BME690` samples every `3000 ms` in clean air (`< 650 ppm`) and accelerates to `1000 ms` on gas rise (`>= 650 ppm`).
- **True LCD Idle Quiescence, `I2S0` Idle Close & `WIFI_PS_MIN_MODEM`**: After `20 s` idle in `NORMAL`, `lcd_power_service()` stops LVGL + `CST816S` `I2C_NUM_0` polling (`lvgl_port_stop()`) and renders a full-black IPS frame while keeping `Q2` (`LCD_3V3`) at `3.3 V` whenever `CST816S` is attached on shared `I2C_NUM_0` (preventing delayed `CST816S` brownout SDA glitches on un-CRC'd `BME690` reads; in headless mode without `CST816S`, `Q2` cuts `LCD_3V3` completely); `I2S0` stays closed until an alarm occurs; Wi-Fi 6 runs in `WIFI_PS_MIN_MODEM` (`~65–75 mA` saved) with a `14 dBm` (`< 1C`) max TX cap, disconnected STA modem sleep, `3 min` BLE provisioning timeout, and batched delta/`180 s` RainMaker reporting.

---

## Part 3: Project Creation & Registry Component Integration

### 3.1 Prerequisites

- **ESP-IDF `v6.2`** installed and exported in your shell environment.
- **ESP-SensairShuttle** development board (`ESP32-C5-WROOM-1-N16R8`) with **ShuttleBoard-BME690** and **1.83" LCD** installed.

### 3.2 Complete Project Layout

```text
esp-co2-safety-demo/
├── CMakeLists.txt
├── partitions.csv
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
    ├── iiot_rainmaker.c
    ├── iiot_rainmaker.h
    ├── ui_dashboard.c
    ├── ui_dashboard.h
    └── ulp/
        ├── CMakeLists.txt
        └── main.c
```

### 3.3 Pulling Components from the ESP Component Registry (`main/idf_component.yml`)

In `main/idf_component.yml`, all components (`espressif/esp-bist`, `espressif/bme690`, `espressif/esp_sensairshuttle`, `espressif/esp_rainmaker`, and `espressif/rmaker_app_network`) are fetched directly from `components.espressif.com`:

```yaml
dependencies:
  idf: "=6.2"
  espressif/esp-bist:
    version: "==2.0.0-rc.1"
  espressif/bme690:
    version: "^1.1.0"
  espressif/esp_sensairshuttle:
    version: "^1.0.0"
  espressif/esp_rainmaker:
    version: "^1.17.0"
  espressif/rmaker_app_network:
    version: "^1.4.5"
```

### 3.4 Configuring `sdkconfig.defaults`

```ini
# Target & Flash configuration for ESP-SensairShuttle (ESP32-C5)
CONFIG_IDF_TARGET="esp32c5"
CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y
CONFIG_ESPTOOLPY_FLASHSIZE="8MB"

# Enable 8 MB PSRAM on ESP32-C5-WROOM-1-N16R8 (used for LVGL draw buffers
# so SPI LCD DMA stays outside the internal SRAM span marched by BIST_HD_AUDIT_RAM)
CONFIG_SPIRAM=y
CONFIG_SPIRAM_USE_MALLOC=y
CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384
CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=32768

# LVGL Fonts for 240x284 Industrial Dashboard
CONFIG_LV_FONT_MONTSERRAT_12=y
CONFIG_LV_FONT_MONTSERRAT_14=y
CONFIG_LV_FONT_MONTSERRAT_28=y

# Enable ULP LP-Core Safety Companion (128-byte PMP-aligned)
CONFIG_ULP_COPROC_ENABLED=y
CONFIG_ULP_COPROC_TYPE_LP_CORE=y
CONFIG_ULP_COPROC_RESERVE_MEM=16128

# FFI-Compliant HP DFS (160 MHz <-> 48 MHz XTAL) + Tickless WFI (light_sleep=false)
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_160=y
CONFIG_PM_ENABLE=y
CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=n
CONFIG_FREERTOS_USE_TICKLESS_IDLE=y
CONFIG_PM_TICKLESS_IDLE_WAITI=y

# ESP-BIST Core Diagnostics (LP Companion)
CONFIG_ESP_BIST=y
CONFIG_ESP_BIST_CPU_REG_TEST=y
CONFIG_ESP_BIST_CPU_CSR_REG_TEST=y
CONFIG_ESP_BIST_STACK_TEST=y
CONFIG_ESP_BIST_MEMORY_RAM_TEST=y
CONFIG_ESP_BIST_RAM_PARTITION_SIZE=64
CONFIG_ESP_BIST_MEMORY_FLASH_TEST=y
CONFIG_ESP_BIST_WDT_TIMEOUT_US=250000

# ESP-BIST Host Diagnostics (LP Companion <-> HP Host Agent Supervision)
CONFIG_ESP_BIST_HOST_DIAGNOSTICS=y
CONFIG_ESP_BIST_HD_AUDIT_QA=y
CONFIG_ESP_BIST_HD_AUDIT_CHECKPOINT=y
CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=6
CONFIG_ESP_BIST_HD_AUDIT_IRQ_LATENCY=y
CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US=25000
CONFIG_ESP_BIST_HD_AUDIT=y
CONFIG_ESP_BIST_HD_AUDIT_CPU=y
CONFIG_ESP_BIST_HD_AUDIT_CSR=y
CONFIG_ESP_BIST_HD_AUDIT_RAM=y
CONFIG_ESP_BIST_HD_LOCK_LP_MEM_PMP=y
```

### 3.5 Registering Sources & ULP Sub-Project in `main/CMakeLists.txt`

```cmake
set(app_sources
    "main.c"
    "relay_actuator.c"
    "co2_sensor.c"
    "app_controller.c"
    "ui_dashboard.c"
)

idf_component_register(SRCS ${app_sources}
                       INCLUDE_DIRS "."
                       REQUIRES ulp esp-bist esp_driver_gpio esp_timer bme690 i2c_bus esp_sensairshuttle
                       WHOLE_ARCHIVE)

ulp_add_project("ulp_co2_safety" "${CMAKE_CURRENT_LIST_DIR}/ulp/"
                LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}")
```

---

## Part 4: Step-by-Step Firmware Walkthrough

### Step 4.1: LP Safety Companion (`main/ulp/main.c`)

The LP-core firmware runs `bist_hd_companion_init()` and `bist_hd_companion_loop()` with `RUNTIME_INTERVAL_US = 120000` (`~135 ms` supervision period, cutting HP `BIST_HD_AUDIT_RAM` active CPU load by `~5.4x` for `200 mAh` battery operation and avoiding `102.4 ms` Wi-Fi DTIM beacon phase-locking):

```c
int main(void)
{
    if (bist_hd_companion_init() != 0) {
        return 0;
    }

    while (1) {
        bist_hd_companion_loop();
        bist_hd_comp_port_delay_us(RUNTIME_INTERVAL_US);
    }

    return 0;
}
```

> **Critical Implementation Note (`[ISS-012]`)**: Never override `bist_hd_safe_state()` in a separate translation unit without understanding `s_in_safe_state` in `bist_hd_companion.c`. The library's built-in `bist_hd_safe_state()` sets the file-static `s_in_safe_state = true` flag that causes `bist_hd_companion_loop()` to stop calling `lp_wdt_feed()`. Keeping `main/ulp/main.c` identical to `samples/idf/main/ulp/main.c` ensures that any LP or HP diagnostic failure latches `s_in_safe_state = true` and triggers the `50 ms` LP WDT hardware reset.

---

### Step 4.2: Fail-Safe Relay Driver with Digital I/O Readback Diagnostics (`main/relay_actuator.c`)

Under **IEC 60730-1 Annex H (Clause H.2.16.7)**, `GPIO4` (`CONFIG_CO2_RELAY_GPIO`) is configured with **`GPIO_MODE_INPUT_OUTPUT`** and internal pull-down enabled so `gpio_get_level(GPIO_NUM_4)` reads the physical pad voltage while driving the output.

> **Hardware Pin-Mux Pitfall (`[ISS-010]`)**: On `ESP32-C5`, `LP_CORE_UART_DEFAULT_CONFIG()` defaults LP UART RX to `GPIO4` and TX to `GPIO5`. Calling `lp_core_uart_init()` with default pins switches `GPIO4` to `RTC_GPIO_MODE_INPUT_ONLY`, disconnecting the HP output driver! Therefore, `lp_uart_init()` sets `tx_io_num = GPIO_NUM_NC` and `rx_io_num = GPIO_NUM_NC` to preserve `GPIO4` (Relay) and `GPIO5` (`BSP_LCD_EN`) for the HP GPIO matrix.

---

### Step 4.3: Plausibility-Checked Environmental Sensing with ShuttleBoard-BME690 (`main/co2_sensor.c`)

`main/co2_sensor.c` implements a **non-blocking two-phase forced-mode state machine** (`MEAS_PHASE_IDLE` -> `MEAS_PHASE_HEATING` at `320 C` for `100 ms` with `OS_2X/2X/1X` oversampling) and **adaptive battery-saving cadence** (`3000 ms` in clean air `< 650 ppm`, automatically accelerating to `1000 ms` when `eCO2 >= 650 ppm`) so measurement heating never blocks the supervision loop while cutting `320 C` hotplate energy by `~3x`. Every sample is checked against `CO2_SENSOR_FAULT_I2C_COMM`, `CO2_SENSOR_FAULT_CHIP_ID` (`0x61`), `CO2_SENSOR_FAULT_GAS_VALID`, `CO2_SENSOR_FAULT_HEAT_STAB`, `CO2_SENSOR_FAULT_RANGE`, and `CO2_SENSOR_FAULT_STUCK`.

---

### Step 4.4: Supervised Application Controller & Telemetry Collector (`main/app_controller.c`)

`main/app_controller.c` is the **supervised QM application**:
1. **Process Control (`evaluate_co2_control_logic`)**: Compares plausible `eCO2` readings against `800 ppm` (`WARNING`) and `1000 ppm` (`CO2_ALARM`) with `150 ppm` hysteresis (recovery at `<= 850 ppm`) to control the `GPIO4` relay.
2. **Peripheral Plausibility & Alive Checkpoint Gating**: Calls `bist_hd_checkpoint_reached()` only when `co2_sensor_service()` and `relay_actuator_verify_readback()` pass (and no button fault injection is active).
3. **Read-Only Telemetry Collection (`app_telemetry_t`)**: Collects `LP_STATUS` masks and HDA audit durations via `bist_hd_agent_wait_lp_status()` and `bist_hd_agent_audit_get()` for the LCD HMI.

---

### Step 4.5: Industrial HMI Dashboard on 1.83" LCD & On-Demand Audible Speaker Buzzer (`main/ui_dashboard.c`)

`main/ui_dashboard.c` uses `espressif/esp_sensairshuttle` to drive the 240x284 ST7789P3 SPI LCD and on-demand I2S0 PDM Speaker Amplifier (`PA_CTL=GPIO1`, `PDM_P=GPIO7`, `PDM_N=GPIO8`):

- **Freedom From Interference (`[ISS-004]`)**: LVGL draw buffers are allocated in **PSRAM (`buff_spiram = true`)** so SPI LCD DMA transfers never touch the internal SRAM span (`_bist_hp_ram_start`..`_bist_hp_ram_end`) marched by `BIST_HD_AUDIT_RAM`.
- **2-Screen Swipeable LVGL `lv_tileview` Layout (`240x284`)**:
  - **Screen 1 — Tile `(0, 0)` (Main IEC 60730 Safety Dashboard)**:
    1. **Top Status Banner (`y=0..30`)**: Centered color-coded state (`NORMAL - SAFE`, `CO2 WARNING`, `CO2 ALARM - TRIP`, `FAULT: HANG INJ`).
    2. **Process & eCO2 Card (`y=33..115`)**: Large 28-pt `eCO2 (ppm)` readout, live IIoT Cloud / BLE status + LP mailbox heartbeat (`CLOUD_OK` / `BLE_PROV` + `*LP:<count>`), `W:800 A:1000 Rec<=850 ppm` setpoints, and live `T`, `RH`, `Gas (kOhm)`, and `IAQ`.
    3. **Fail-Safe Relay, Buzzer & I/O Card (`y=118..154`)**: `RELAY: CLOSED (1)` (green) vs `RELAY: OPEN (0)` (red) badge + `IO4:OK/ERR`, `BUZ:ON/OFF`, and `SENS:OK/ERR` status.
    4. **LP<->HP Mailbox Communication Bar (`y=157..197`)**: Live `MBX:ACTIVE | QA/IRQ:OK`, `RX:<count>`, `CKPT:<count>`, and raw `LP_STATUS` hex mask (`M:40000067h`).
    5. **Granular LP BIST & HP Audit Matrix (`y=200..280`)**:
       - Six individual LP-Core BIST badges: `LP:REG`, `LP:CSR`, `LP:MAR`, `LP:ABR`, `LP:STK`, `LP:CRC`.
       - Three HP-Core Host Audit badges with live execution duration: `HP:CPU 0m`, `HP:CSR 0m`, `HP:RAM 10m`.
  - **Screen 2 — Tile `(1, 0)` (Slide Left: ESP RainMaker QR Code & Provisioning Status)**:
    1. **Top Header Banner (`y=0..30`)**: `"ESP RAINMAKER IIoT"` color-coded by cloud state (`BLUE` = BLE Provisioning, `AMBER` = Claiming / Wi-Fi Connecting, `GREEN` = Cloud Connected).
    2. **Provisioning Status Badge (`y=34..62`)**: Displays `"SCAN QR IN RAINMAKER APP"`, `"ASSISTED CLAIMING..."`, `"CONNECTING TO WIFI 6..."`, or `"CLOUD CONNECTED (mTLS)"`.
    3. **Centered Scannable QR Code (`y=66..220`)**: High-contrast `lv_qrcode` widget rendering `{"ver":"v1","name":"PROV_xxxxxx","pop":"xxxxxxxx","transport":"ble"}` for instant scanning in the ESP RainMaker iOS/Android mobile app.
    4. **Device Credentials & Node ID Footer (`y=224..280`)**: Displays `BLE:PROV_xxxxxx | PoP:xxxxxxxx`, `Node:<node_id>`, and `"< Swipe Right"`.

---

### Step 4.6: ESP RainMaker IIoT Cloud & Safety-Clamped Remote Control (`main/iiot_rainmaker.c`)

`main/iiot_rainmaker.c` integrates `espressif/esp_rainmaker` and `espressif/rmaker_app_network`:
1. **Provisioning, Assisted Claiming & Radio Power Save**: Uses BLE provisioning (`POP_TYPE_MAC`, `3 min` advertising timeout), Assisted Claiming (`CONFIG_ESP_RMAKER_ASSISTED_CLAIM=y`), `WIFI_PS_MIN_MODEM`, disconnected STA modem sleep (`CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=y`), and a `14 dBm` max TX power cap (`< 1C` peak current on `200 mAh` LiPo).
2. **Event-Driven Batched Work Queue Reporting**: `iiot_rainmaker_service()` dispatches single-batch parameter updates (`esp_rmaker_report_updated_params`) and mobile push notifications (`esp_rmaker_raise_alert`) via `esp_rmaker_work_queue_add_task()` immediately (`0 ms` delay) on safety state transitions, on `>= 50 ppm` eCO2 shifts, or every `180 s` steady-state heartbeat.
3. **Safety-Clamped Remote Write Policy (`co2_rmaker_write_cb`)**:
   - `Relay Closed (Normal)` is strictly `PROP_FLAG_READ` (cannot be overridden remotely).
   - `Acknowledge Alarm` triggers `app_controller_acknowledge_alarm()`, which only unlatches the relay if `eCO2 <= recovery_threshold_ppm`.
   - `Warning Threshold (ppm)` and `Alarm Threshold (ppm)` sliders are validated by `app_controller_set_thresholds()` to enforce `warning_ppm + 150 <= alarm_ppm`.
- **FFI-Safe True LCD Idle Sleep & `I2C_NUM_0` Touch Quiescence (`lcd_power_service`)**:
  - After `CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC` (`20 s`) of inactivity in `APP_STATE_NORMAL`, `ui_dashboard.c` calls `lvgl_port_stop()` (stopping the `100 Hz` LVGL tick timer and halting `33 Hz` `CST816S` polling on shared `I2C_NUM_0`), sends ST7789 `DISPOFF + SLPIN`, and tests `bsp_feature_enable(BSP_FEATURE_LCD, false)` (`GPIO5 = HIGH` cutting `~25–30 mA` backlight via `Q2`) guarded by `co2_sensor_check_bus_health()` (`20 ms` `CHIP_ID` probe on `0x76`). If an attached V1.0 `CST816S` clamps `SDA`/`SCL` when `LCD_3V3=0V`, `Q2` is restored within `< 5 ms` and safe controller sleep (`SLPIN + DISPOFF + lvgl_port_stop()`) is latched.
  - Short-pressing `GPIO28` (`ui_dashboard_notify_activity()`) or entering `WARNING`, `CO2_ALARM`, or `PERIPH_FAULT` wakes the panel via a non-blocking timestamped state machine (`0 ms` `vTaskDelay` on `main_task`) before `update_buzzer_state()` runs.
- **On-Demand Event-Driven Audible Alarm Buzzer Task (`buzzer_audio_task`)**:
  - Initializes the BSP speaker codec via `bsp_audio_codec_speaker_init()` (`44.1 kHz` 16-bit mono I2S PDM TX), primes the software volume block once at startup (`MISRA-C Dir 4.12`), and immediately closes the codec (`esp_codec_dev_close`) so `i2s_channel_disable()` stops continuous `2.82 MHz` PDM bit-streaming/GDMA and releases the `ESP_PM_APB_FREQ_MAX` lock while silent.
  - `buzzer_audio_task` is created once at startup and **parks indefinitely (`ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` — 0% CPU usage, zero wakeups)** while the system is in `INIT`, `NORMAL`, or `WARNING`.
  - When `update_buzzer_state()` detects a transition into `APP_STATE_CO2_ALARM` or `APP_STATE_PERIPH_FAULT`, it wakes `buzzer_audio_task` via `xTaskNotifyGive(s_buzzer_task_handle)`.
  - On wake, the task opens `s_spk_codec`, drives `BSP_SPEAKER_EN` (`GPIO1 = HIGH` with pad readback check), and streams `2.45 kHz` 16-bit PCM bursts from a scratch TX buffer (`~185 ms ON / 185 ms OFF` for `CO2_ALARM`; `~93 ms ON / 90 ms OFF` rapid siren for `PERIPH_FAULT`). When the alarm clears, it flushes silence to the DMA ring buffer, disables `GPIO1` (`LOW` readback verified), closes `I2S0` (`esp_codec_dev_close`), and returns to `portMAX_DELAY` sleep.

---

## Part 5: Building, Flashing & Annotated Serial Output

```bash
. $IDF_PATH/export.sh
rm -f sdkconfig
idf.py set-target esp32c5
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Expected serial output on ESP-SensairShuttle:
```text
I (...) ui_dash: On-demand BSP Speaker buzzer task ready (I2S0 closed while idle)
I (...) ESP-SensairShuttle: Display initialized with resolution 240x284
I (...) ui_dash: 1.83" ST7789P3 LCD 3-screen tileview initialized (240x284)
I (...) relay_io: Initialized fail-safe relay on GPIO4 (state=DE-ENERGIZED/LOW, readback=OK)
I (...) app_ctrl: === Post-Boot LP BIST Telemetry (8000005bh) ===
I (...) app_ctrl: Post-boot BIST: PASS
I (...) relay_io: Post-boot I/O self-test: PASS (GPIO4 verified LOW / de-energized)
I (...) co2_sensor: ShuttleBoard-BME690 initialized at I2C 0x76 (chip_id=0x61, meas_window=142 ms)
I (...) app_ctrl: Application Controller initialized -> State=NORMAL, Relay=ENERGIZED (Warning=800 ppm, Alarm=1000 ppm, Recovery<=850 ppm)
I (...) co2_safety: [Loop 10 | AppState=NORMAL | MBX=ACTIVE (RX=11 CKPT=10)] LP_BIST=PASS (40000067h) | HP_Audit=PASS [CPU=0ms CSR=0ms RAM=10ms] | Relay[GPIO4]=CLOSED/ENERGIZED (rdbk=1:OK)
I (...) co2_safety: [BME690 #1 | AppState=NORMAL] eCO2=400 ppm (Warn=800 Alarm=1000 Rec<=850) | IAQ=25 | T=28.60 C | RH=53.4 % | P=925.5 hPa | Gas=84000 Ohm (base=84000) | Relay=CLOSED(1) | plaus=PASS (fault=0x00)
```

---

## Part 6: Hands-On Verification & Fault-Injection Exercises

### Exercise 1: High-CO2 Process Alarm Trip & Hysteresis Recovery

1. Observe the 1.83" LCD in clean air: top banner is green (`NORMAL - SAFE`), `RELAY: CLOSED (1)` is green, and all 9 BIST/Audit badges (`LP:REG`..`HP:RAM`) are green.
2. Breathe gently onto the **ShuttleBoard-BME690** sensor on the back of the board.
3. **Expected Result**:
   - When `eCO2 >= 800 ppm`, the top banner turns amber (`CO2 WARNING`) while the relay stays closed.
   - When `eCO2 >= 1000 ppm`, the top banner turns red (`CO2 ALARM - TRIP`), the speaker sounds the `2.45 kHz` alarm pulse, and the relay immediately trips open (`RELAY: OPEN (0)`, `GPIO4 = LOW`).
   - Stop breathing on the sensor; once `eCO2 <= 850 ppm` (hysteresis recovery), the relay automatically re-energizes (`RELAY: CLOSED (1)`) and the banner returns to `NORMAL - SAFE`.

---

### Exercise 2: Simulated QM Host Hang / Checkpoint Starvation (Button Long-Press)

1. While running in `NORMAL - SAFE` (or `CO2 ALARM`), **press and hold the `Boot` button (`GPIO28`) for `2.5 seconds`**.
2. **Expected Result**:
   - The LCD banner switches to `FAULT: HANG INJ`, `MBX:CKPT_WITHHELD` appears in the mailbox bar, `RELAY: OPEN (0)` turns red (`GPIO4 = LOW`), and `CKPT` stops incrementing while `RX` continues to count up for 6 loops.
   - After 6 companion loops (`~810 ms`) + `250 ms` LP WDT (`~1.06 s` FTTI), the LP Safety Companion detects `ckpt miss`, enters `bist_hd_safe_state()`, stops feeding the LP WDT, and **resets the entire ESP32-C5 SoC** (`rst:0x10 (LP_WDT_SYS)`), rebooting cleanly back into Post-Boot BIST verification!

---

### Exercise 3: Actuator Digital I/O Readback Fault Test (IEC 60730 H.2.16.7)

1. While `RELAY: CLOSED (1)` (`GPIO4 = HIGH`), momentarily jumper **Pin 2 (`GPIO4`)** to **Pin 4 (`GND`)** on the 4-pin External Pin Interface.
2. **Expected Result**:
   - `relay_actuator_verify_readback()` detects `commanded=1, actual=0`, the LCD displays `PERIPHERAL FAULT` and `IO4 RDBK: ERR`, `GPIO4` is forced `LOW`, and checkpoints are withheld (`MBX:CKPT_WITHHELD`) until the LP Safety Companion resets the SoC via the LP WDT.
