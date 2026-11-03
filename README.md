# Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Demo on ESP-SensairShuttle

An end-to-end tutorial and reference application demonstrating how to build an **IEC 60730-1 Annex H (Class B)** safety-supervised environmental sensing and fail-safe relay control system on the **ESP-SensairShuttle (`ESP32-C5`)** using the official [`espressif/esp-bist`](https://components.espressif.com/components/espressif/esp-bist) library from the ESP Component Registry.

---

## Part 1: Introduction & IEC 60730 Class B Architecture

### 1.1 Why IEC 60730 Class B Matters for Environmental & HVAC Controls

Industrial and commercial HVAC controllers, demand-controlled ventilation (DCV) dampers, and indoor air quality (IAQ) safety shutoffs rely on embedded microcontrollers to monitor CO2 concentration and actuate ventilation or cutoff relays. Under **IEC 60730-1 Annex H (Class B)**, the control software must prevent unsafe operation even in the presence of single-point hardware faults in the MCU—such as stuck CPU registers, corrupted SRAM bits, bit-rot in Flash, stack overflows, or a hung RTOS task on the main processor.

### 1.2 Dual-Core Asymmetric Safety Architecture on ESP32-C5

The **ESP32-C5** inside the **ESP-SensairShuttle** contains two independent RISC-V processors on a single die:
1. **HP-Core (High-Performance 32-bit RISC-V @ 240 MHz)**: Runs ESP-IDF and FreeRTOS (Quality Managed / QM environment), handling sensor drivers, control state machines, UI rendering, and the **ESP-BIST Host Diagnostic Agent (HDA)**.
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
            SUP["Application Supervision Loop<br/>Post-Boot Gate + Alive Checkpoints"]
            SUP -->|"bist_hd_checkpoint_reached()"| HDA
        end

        LPCOMP <-->|"PMU Software Mailbox + IRQ<br/>Tagged 4-Word Frames (0xB5)"| HDA
    end
```

### 1.3 What ESP-BIST Verifies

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

---

## Part 3: Project Creation & `espressif/esp-bist` Registry Integration

### 3.1 Prerequisites

- **ESP-IDF `v6.2`** installed and exported in your shell environment.
- **ESP-SensairShuttle** development board (`ESP32-C5-WROOM-1-N16R8`).

### 3.2 Project Layout (Iteration 1)

```text
esp-co2-safety-demo/
├── CMakeLists.txt
├── sdkconfig.defaults
├── REQUIREMENTS.md
├── README.md
└── main/
    ├── CMakeLists.txt
    ├── idf_component.yml
    ├── main.c
    └── ulp/
        ├── CMakeLists.txt
        └── main.c
```

### 3.3 Pulling `espressif/esp-bist` from the ESP Component Registry

In `main/idf_component.yml`, the project declares a direct dependency on `espressif/esp-bist` from `components.espressif.com`:

```yaml
dependencies:
  idf: "=6.2"
  espressif/esp-bist:
    version: "==2.0.0-rc.1"
```

When you run `idf.py set-target esp32c5` or `idf.py build`, the IDF Component Manager automatically downloads `espressif/esp-bist` into `managed_components/espressif__esp-bist` and injects two key build hooks via its `project_include.cmake`:
1. **`ESP_BIST_LP_LINKER_LAYOUT`**: Custom LP SRAM linker layout that reserves the `.safe_ram`, `.bist_ram_test_buf`, and `.bist_crc_placeholder` sections for the LP companion.
2. **HP Linker Fragment (`hd_ram_idf.lf`)**: Brackets HP internal `.data`/`.bss` with `_bist_hd_ram_start` and `_bist_hd_ram_end` so `BIST_HD_AUDIT_RAM` can perform non-destructive windowed March-A testing at runtime.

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
CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=3
CONFIG_ESP_BIST_HD_AUDIT_IRQ_LATENCY=y
CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US=5000
CONFIG_ESP_BIST_HD_AUDIT=y
CONFIG_ESP_BIST_HD_AUDIT_CPU=y
CONFIG_ESP_BIST_HD_AUDIT_CSR=y
CONFIG_ESP_BIST_HD_AUDIT_RAM=y
```

### 3.5 Registering the ULP Sub-Project in `main/CMakeLists.txt`

The HP `main/CMakeLists.txt` registers `main.c` with `WHOLE_ARCHIVE` (ensuring linker symbols used by ESP-BIST audits remain retained) and attaches the LP companion subproject using `${ESP_BIST_LP_LINKER_LAYOUT}`:

```cmake
set(app_sources "main.c")

idf_component_register(SRCS ${app_sources}
                       REQUIRES ulp esp-bist
                       WHOLE_ARCHIVE)

ulp_add_project("ulp_co2_safety" "${CMAKE_CURRENT_LIST_DIR}/ulp/"
                LINKER_LAYOUT "${ESP_BIST_LP_LINKER_LAYOUT}")
```

---

## Step 4.1: LP Safety Companion & HP Host Diagnostics Foundation

### 4.1.1 LP Companion Build & Post-Build CRC Injection (`main/ulp/CMakeLists.txt`)

Inside `main/ulp/CMakeLists.txt`, the ULP subproject adds `${BIST_ROOT_DIR}/src/bist`, links against `bist_esp`, and calls `bist_add_crc_postbuild(${ULP_APP_NAME})`:

```cmake
# BIST library — BIST_ROOT_DIR is injected by esp-bist's project_include.cmake
add_subdirectory(${BIST_ROOT_DIR}/src/bist ${CMAKE_BINARY_DIR}/bist)

target_link_libraries(${ULP_APP_NAME} PUBLIC bist_esp)

bist_add_crc_postbuild(${ULP_APP_NAME})
```

During the build, `bist_add_crc_postbuild()` runs `calculate_crc32.py` on the linked ELF (`ulp_co2_safety.elf`) to patch the `.flash.text` and `.flash.rodata` CRC-32 values directly into `ulp_co2_safety.bin`.

### 4.1.2 LP Companion Firmware (`main/ulp/main.c`)

The LP-core firmware initializes the companion via `bist_hd_companion_init()`, which:
1. Initializes the PMU software mailbox and waits for `BIST_HD_MSG_AGENT_READY` from the HP core.
2. Initializes the LP stack canary (`bist_cpu_stack_overflow_init()`).
3. Executes Post-Boot BIST (`CPU_REG`, `CPU_CSR`, `RAM_MARCH_X`, `RAM_ABRAHAM`, `FLASH_CRC`) and transmits the result mask (`BIST_HD_BIT_POSTBOOT`) to the HP host.
4. Arms the hardware LP Watchdog Timer (`lp_wdt_init(50000)`).

In its main loop, `bist_hd_companion_loop()` feeds the LP WDT, drains alive checkpoints, runs runtime LP BIST, sends `BIST_HD_MSG_LP_STATUS`, challenges the HP host (`BIST_HD_MSG_CHALLENGE`), and dispatches `BIST_HD_MSG_DIAG_REQ` audits (`CPU`, `CSR`, `RAM`).

We also override the weak `bist_hd_safe_state()` hook in `main/ulp/main.c` so that any diagnostic fault logs an explicit safe-state transition, sends `BIST_HD_MSG_SAFE_STATE_NOTIFY` to the HP host, and halts WDT feeding so the LP WDT resets the chip.

### 4.1.3 HP Host Supervision Loop (`main/main.c`)

On the HP core, `app_main()`:
1. Initializes the LP UART (`lp_core_uart_init`) so LP companion logs appear on the main console.
2. Loads and starts `ulp_co2_safety.bin` on the LP core (`ulp_lp_core_load_binary` + `ulp_lp_core_run`).
3. Starts the Host Diagnostic Agent (`bist_hd_agent_start()`), which spawns the high-priority worker task that answers Q&A challenges and executes HP `CPU`, `CSR`, and `RAM` audits.
4. Waits for `BIST_HD_BIT_POSTBOOT` and verifies `(status & BIST_HD_POSTBOOT_ALL_PASS) == BIST_HD_POSTBOOT_ALL_PASS` before entering normal runtime supervision.
5. Periodically waits for `BIST_HD_BIT_RUNTIME`, inspects HP catalog audit results via `bist_hd_agent_audit_get()`, and calls `bist_hd_checkpoint_reached()`.

---

## Building & Verifying Iteration 1

```bash
idf.py set-target esp32c5
idf.py build
idf.py flash monitor
```

Expected serial output on ESP-SensairShuttle:
- `Post-boot BIST: PASS` (`CPU_REG: PASS`, `CPU_CSR: PASS`, `RAM_MARCH_X: PASS`, `RAM_ABRAHAM: PASS`, `FLASH_CRC: PASS`)
- Periodic `[Loop N] Runtime BIST: PASS` (`CPU=OK CSR=OK MARCH_A=OK ABRAHAM=OK STACK=OK`)
- `HP Audits (CPU/CSR/RAM): PASS [CPU=PASS, CSR=PASS, RAM=PASS]`
