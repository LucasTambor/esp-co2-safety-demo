# Functional Safety Specification & Requirements (`REQUIREMENTS.md`)

- **Normative Standard**: **IEC 60730-1 Edition 5.1** (*Automatic electrical controls – Part 1: General requirements*, Annex H: *Requirements for electronic controls*, Clause H.11.12.7 & Table H.1: *Fault/error control techniques for Class B control functions*)
- **Control Classification**: **Class B Control Function** (Software intended to prevent unsafe operation of the controlled equipment in the presence of single-point hardware or software faults)
- **Target Platform**: **ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8`)** + **ShuttleBoard-BME690** + **1.83" ST7789P3 LCD** + **Fail-Safe Relay Actuator (`GPIO4`)**

---

## 1. Purpose, Scope & Architectural Domain Separation

This document defines the System Hazard Analysis, IEC 60730-1 Table H.1 Component & Measure Mapping, Application State Transition Matrix, Fault Tolerant Time Interval (FTTI) Budget, and Functional Safety Requirements (`SR-1` through `SR-14`) for the **Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Actuator Demo**.

The system strictly enforces the **ESP-BIST Host Diagnostics Asymmetric Trust Model**:
1. **LP-Core Safety Companion (`bist_hd_companion` in `main/ulp/main.c`) — The Sole Safety Supervisor (SR Domain)**:
   - Executes deterministic self-tests (LP BIST), owns the hardware **LP Watchdog Timer (LP WDT)**, issues keyed Q&A challenges (`H.2.18.10.2` / `H.2.18.10.4`) and HP hardware catalog audits (`CPU`, `CSR`, `RAM`), verifies checkpoint deadlines, and **exclusively owns global safe-state decisions (`bist_hd_safe_state()`)**.
2. **HP-Core Host Diagnostic Agent (`bist_hd_agent`) — Background Collaborator (SR Collaborator)**:
   - High-priority worker task (`priority 24`) that answers Q&A challenges within the `IRQ_LATENCY` budget, executes `DIAG_REQ` audits on HP `CPU`, `CSR`, and `RAM` (with hardware DMA clock quiescing via `__wrap_bist_ram_test_march_a`), flushes pending checkpoints, and records `LP_STATUS` and audit results for the application to read.
3. **HP-Core Application Controller (`app_controller` in `main/app_controller.c`) — Supervised Entity**:
   - Executes the product control loop at `priority 10` (ShuttleBoard-BME690 sensing, bitwise-inverted shadow state verification, eCO2 hysteresis comparator, and `GPIO4` fail-safe relay actuation).
   - Evaluates application-level peripheral plausibility (`co2_sensor_service()` and `relay_actuator_verify_readback()`) and calls `bist_hd_checkpoint_reached()` **only** when all peripheral and data integrity checks pass.
   - Reads `LP_STATUS` and HP audit slots purely as **read-only telemetry** for serial logging and HMI display (it never duplicates or overrides the LP companion's BIST judgment).
4. **HP-Core Industrial HMI (`ui_dashboard` in `main/ui_dashboard.c`) & IIoT Agent (`iiot_rainmaker` in `main/iiot_rainmaker.c`) — Non-Interfering QM Observers**:
   - Renders `app_telemetry_t` on the 1.83" ST7789P3 SPI LCD (`240x284`) and drives the on-demand I2S0 PDM Speaker (`GPIO1`/`GPIO7`/`GPIO8`, kept closed when silent so `ESP_PM_APB_FREQ_MAX` is released), and publishes telemetry to ESP RainMaker Cloud over Wi-Fi 6 without interfering with `BIST_HD_AUDIT_RAM` or delaying `bist_hd_checkpoint_reached()`.

---

## 2. System Hazard Analysis & IEC 60730-1 Ed 5.1 Table H.1 Mapping

| Hazard ID | Potential Hazard / Failure Mode | Root Cause Examples | IEC 60730-1 Ed 5.1 Table H.1 Component ID & Name | Normative Fault/Error Condition (Table H.1 Col 3) | Normative Class B Measure & Clause (Table H.1 Col 4) | System Safe State & Mitigation |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **HAZ-1** | Undetected corruption of CPU general-purpose registers (`x1`–`x31`) or Control/Status Registers (CSRs) leading to wrong branch or threshold comparison | Stuck-at fault, soft error (SEU), silicon degradation in LP or HP RISC-V core | **1.1 CPU — Registers** | Stuck-at for DC fault | **Periodic self-test** using static memory test (**H.2.16.5**) | LP Companion executes Post-Boot and Runtime CPU/CSR tests on itself and triggers `BIST_HD_AUDIT_CPU` / `BIST_HD_AUDIT_CSR` on the HP host; LP Companion enters `bist_hd_safe_state()` and resets via LP WDT on mismatch. |
| **HAZ-2** | Firmware code or constant table corruption in non-volatile memory | Flash bit-rot, incomplete programming, read-path fault | **4.1 Invariable memory** | All single bit faults | **Periodic modified checksum** (**H.2.19.3.1**, IEEE 802.3 CRC-32) | Compute CRC-32 (`0x04C11DB7`) over `.flash.text` and `.flash.rodata` at build time (`bist_add_crc_postbuild`) and verify at post-boot (`bist_flash_test`, `BIST_HD_BIT_FLASH`). |
| **HAZ-3** | Silent corruption of safety state variables, stack frames, or heap buffers in volatile SRAM, or stuck address lines | Stuck-at, transition, coupling, or address-decoder faults in LP SRAM or HP internal SRAM | **4.2 Variable memory** & **4.3 Addressing** | DC fault and soft/coupling faults; Stuck-at addressing | **Periodic static memory test** (**H.2.19.6** March X / March A) & **One-bit redundancy / complementary shadow storage** (**H.2.19.4.2** / **H.2.18.15**) | LP Companion runs full March X at boot, windowed March A at runtime, and triggers full-memory HP DRAM March A (`BIST_HD_AUDIT_RAM` with DMA clock gating); `app_controller` verifies bitwise-inverted shadow copies (`app_safety_shadow_t`) of all `.dram0.bss` safety state variables every cycle. |
| **HAZ-4** | Stack overflow or underflow corrupting adjacent `.bss`/`.data` memory | Unbounded recursion, unexpected ISR nesting, excessive local allocation | **4.2 Variable memory** & **1.3 Program counter** | DC fault / Stack pointer out of bounds | **Periodic static memory test / sentinel pattern check** (**H.2.19.6**) & **Logical monitoring** (**H.2.18.10.2**) | Place deterministic canary words (`0xDEADBEEF`) at stack boundaries (`bist_cpu_stack_overflow_init`) and verify integrity every runtime cycle (`bist_cpu_stack_overflow_check`, `BIST_HD_BIT_STACK`). |
| **HAZ-5** | HP host processor hang, task starvation, priority inversion, ISR storm, or runaway PC execution | RTOS deadlock, infinite loop, missing or excessive interrupts, clock drift | **1.3 Program counter**, **2 Interrupt handling and execution**, **3 Clock**, **5.1/5.2 Internal data path**, & **6.3 External communication timing** | Stuck-at PC; No interrupt or too frequent interrupt; Wrong frequency; Wrong point in time | **Time-slot and logical monitoring** (**H.2.18.10.4**, **H.2.18.10.2**) & **Protocol / CRC check** (**H.2.18.14**, **H.2.19.4.1**) | LP Companion challenges HDA via keyed CRC-32 Q&A (`BIST_HD_AUDIT_QA`), enforces IRQ latency budget (`BIST_HD_AUDIT_IRQ_LATENCY`), verifies monotonic alive checkpoints (`BIST_HD_AUDIT_CHECKPOINT`), and withholds LP WDT feed (`50 ms` timeout) on any violation. |
| **HAZ-6** | Relay actuator GPIO pin (`GPIO4`) or buzzer enable (`GPIO1`) stuck HIGH (shorted to `VDD`), stuck LOW (shorted to `GND`), or output latch mismatch | External wiring short on header `CN4`, ESD pad damage, LP UART default pin allocation | **7.1 Digital I/O** | Fault conditions specified in Clause **H.27.1.2** (pin short/open) | **Output verification / pad readback** (**H.2.18.12**), **Plausibility check** (**H.2.18.13**), & **Periodic test pattern / dark-pulse test** (**H.2.16.7**) | Configure `GPIO4` and `GPIO1` as `GPIO_MODE_INPUT_OUTPUT`; wire relay in fail-safe **De-Energize to Trip** polarity; verify `gpio_get_level()` matches commanded state every cycle; run periodic `15 us` dark-pulse stuck-high test on `GPIO4` while energized (external NC mirror contact documented in `HARDWARE_IMPROVEMENTS.md` `HW-IMP-4`). |
| **HAZ-7** | Detached, unpowered, unheated, out-of-range, frozen, or baseline-drifted environmental/CO2 sensor (`BME690`) causing silent under-reporting of CO2 | Disconnected ShuttleBoard-BME690, I2C bus contention, MOX heater failure, ADC/register freeze, slow downward baseline drift | **5.1/5.2 Data path**, **6.1/6.3 Communication**, & **7.2.1/7.2.2 Analog / Sensor I/O** | Fault conditions specified in Clause **H.27.1.2** & wrong data / wrong point in time | **Plausibility check** (**H.2.18.13**), **Time-slot / timeout monitoring** (**H.2.18.10.4**), & **Transfer redundancy / retry** (**H.2.18.2.2**) | Use bounded `60 ms` I2C master transactions with automatic retry; verify `chip_id == 0x61`, heater stability (`BME69X_GASM_VALID_MSK | BME69X_HEAT_STAB_MSK`), physical bounds (`T`, `RH`, `P`, `Gas`), stuck-sample counter, and downward baseline drift floor (`>= 78%` of clean-air seed). |
| **HAZ-8** | Relay contact chatter / rapid oscillation when ambient CO2 hovers near the alarm threshold | Sensor noise or turbulent airflow around the trip setpoint | **7.1 Digital I/O** & **7.2 Analog I/O** | Unstable transition at threshold boundary | **Plausibility check & hysteresis deadband** (**H.2.18.13**) | Enforce a deadband hysteresis (`CONFIG_CO2_HYSTERESIS_PPM = 150 ppm`) below `CONFIG_CO2_ALARM_THRESHOLD_PPM` (`1000 ppm`) and optional manual operator acknowledgement (`CONFIG_CO2_RELAY_MANUAL_LATCH`) before re-energizing the relay. |
| **HAZ-9** | QM HMI / LCD SPI DMA or Wi-Fi/BLE DMA corrupting internal SRAM during `BIST_HD_AUDIT_RAM` or blocking the safety control loop | Hardware DMA writing into internal DRAM while CPU interrupts are masked during March-A, or UI task contention | **4.2 Variable memory** & **H.11.12.7 Freedom From Interference (FFI)** | Non-CPU bus-master write corruption during destructive RAM March | **Safe-DMA draw stripe** (`.dram0.safe_ram`) & **Wait-free QM worker handoff** (**H.2.18.10.4**) | Allocate the `240x20` `esp_display_present` SPI DMA draw stripe in `s_safe_dma_pool` (`.dram0.safe_ram`) outside the March-A span; elevate `main_task` to priority `10` and hand off telemetry wait-free (`< 5 us`) to `hmi_worker` (priority `3`, PSRAM stack). |
| **HAZ-10** | QM IIoT network stack (ESP RainMaker) delaying safety loop checkpoints or issuing unsafe remote relay/threshold commands | Blocking network connect call, or invalid/unsafe remote parameter write from mobile app | **6.1/6.3 External communication** & **H.11.12.7 FFI** | Wrong data or wrong point in time from external network | **Plausibility check / range clamping** (**H.2.18.13**) & **Asynchronous work-queue isolation** (**H.2.18.10.4**) | Run `app_network_start()` in a priority-2 background task after safety init; offload MQTT reports to `esp_rmaker_work_queue_add_task()`; enforce `PROP_FLAG_READ` on relay state and clamp remote thresholds via `app_controller_set_thresholds()`. |

---

## 3. Application Controller State Transition Matrix (`app_controller`)

```mermaid
stateDiagram-v2
    [*] --> APP_STATE_INIT : Power-On / Reset (GPIO4 = LOW)
    APP_STATE_INIT --> APP_STATE_NORMAL : LP Post-Boot Status + Relay Self-Test + BME690 Init + Warmup Loops PASS (GPIO4 = HIGH)
    APP_STATE_INIT --> APP_STATE_PERIPH_FAULT : Relay I/O or BME690 Init Fails (GPIO4 = LOW, Withhold Checkpoints)

    APP_STATE_NORMAL --> APP_STATE_WARNING : eCO2 >= 800 ppm (GPIO4 = HIGH)
    APP_STATE_WARNING --> APP_STATE_NORMAL : eCO2 < 800 ppm (GPIO4 = HIGH)

    APP_STATE_NORMAL --> APP_STATE_CO2_ALARM : eCO2 >= 1000 ppm (GPIO4 = LOW, Buzzer = ON)
    APP_STATE_WARNING --> APP_STATE_CO2_ALARM : eCO2 >= 1000 ppm (GPIO4 = LOW, Buzzer = ON)

    APP_STATE_CO2_ALARM --> APP_STATE_NORMAL : eCO2 <= 850 ppm [& Ack if Latch=y] (GPIO4 = HIGH, Buzzer = OFF)

    APP_STATE_NORMAL --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback/Dark-Pulse, Shadow Data, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)
    APP_STATE_WARNING --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback/Dark-Pulse, Shadow Data, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)
    APP_STATE_CO2_ALARM --> APP_STATE_PERIPH_FAULT : Sensor Plausibility, GPIO4 Readback/Dark-Pulse, Shadow Data, or Injected Hang Fault (GPIO4 = LOW, Withhold Checkpoints)

    APP_STATE_PERIPH_FAULT --> [*] : LP Companion Detects Missed Checkpoint Deadline -> LP WDT Hardware Reset (~1.05 s max)
```

| State | Relay Coil (`GPIO4`) | Audible Buzzer (`GPIO1`/`7`/`8`) | LCD Top Banner | Alive Checkpoints (`bist_hd_checkpoint_reached`) |
| :--- | :---: | :---: | :---: | :--- |
| **`APP_STATE_INIT`** | `LOW (0)` (OPEN / Safe) | `OFF` (`I2S0` closed) | `BOOT BIST INIT` (Blue) | Sent during 4-loop startup warmup |
| **`APP_STATE_NORMAL`** | `HIGH (1)` (CLOSED / Normal) | `OFF` (`I2S0` closed) | `NORMAL - SAFE` (Green) | Active every loop |
| **`APP_STATE_WARNING`** | `HIGH (1)` (CLOSED / Normal) | `OFF` (`I2S0` closed) | `CO2 WARNING` (Amber) | Active every loop |
| **`APP_STATE_CO2_ALARM`** | `LOW (0)` (OPEN / Safe) | `ON` (`185 ms` pulse) | `CO2 ALARM - TRIP` (Red) | Active every loop (MCU & peripherals healthy; process tripped) |
| **`APP_STATE_PERIPH_FAULT`** | `LOW (0)` (OPEN / Safe) | `ON` (`93 ms` rapid siren) | `PERIPHERAL FAULT` / `FAULT: HANG INJ` (Red) | **Withheld (`LP_LINK_CKPT_WITHHELD`)** -> LP WDT resets SoC |

---

## 4. Fault Tolerant Time Interval (FTTI) & Timing Budget (IEC 60730-1 Table H.1 Component 6.3)

| Timing Parameter | Configuration Symbol | Configured Value | Safety & Low-Power FFI Rationale |
| :--- | :--- | :--- | :--- |
| **HP CPU Frequency Scaling (DFS)** | `CONFIG_PM_ENABLE=y` + `CONFIG_PM_TICKLESS_IDLE_WAITI=y` | `160 MHz` Active / `48 MHz` XTAL Idle (`light_sleep_enable = false`) | Disables PLL and suppresses OS ticks in `WFI` while keeping locked silicon PMP CSRs live (`CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=n`), `GPIO4` active latch intact, and `< 2 us` `PMU_LP_TRIGGER_HP` wakeup (`esp_pm_impl_isr_hook` auto-locks `160 MHz` before `bist_hd_agent` audits). |
| **LP Companion Loop Cadence** | `RUNTIME_INTERVAL_US` + BIST execution | `~135 ms` per loop (`120 ms` interval) | Cuts HP `BIST_HD_AUDIT_RAM` active CPU load by `~5.4x` (`7.4%` vs `40%`) for `200 mAh` battery life and stays incommensurate with `102.4 ms` Wi-Fi DTIM beacons. |
| **LP Hardware Watchdog Timeout** | `CONFIG_ESP_BIST_WDT_TIMEOUT_US` | `250,000 us` (`250 ms`) | Exceeds `120 ms` interval + `50 ms` Q&A window during healthy loops while guaranteeing hardware SoC reset within `250 ms` after `bist_hd_safe_state()`. |
| **Q&A Challenge Window** | `CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US` | `50,000 us` (`50 ms`) | Maximum round-trip window for the HP agent to compute `bist_hd_challenge_answer()`. |
| **Q&A IRQ Latency Budget** | `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US` | `25,000 us` (`25 ms`) | Detects interrupt storms or priority inversions on the HP core while accommodating RF calibration critical sections. |
| **HP Diagnostic Audit Timeout** | `CONFIG_ESP_BIST_HD_DIAG_TIMEOUT_US` | `1,000,000 us` (`1000 ms`) | Accommodates full live HP DRAM March-A (`~12 ms` at `160 MHz`) while LP companion feeds LP WDT during the wait. |
| **Alive Checkpoint Deadline** | `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS` | `6 loops` (`~810 ms`) | Bounds worst-case HP main-loop hang detection + LP WDT reset to `~1060 ms` (`~1.06 s` FTTI) while accommodating ESP-IDF's `~550 ms` `esp_wifi_start()` RF calibration burst. |

---

## 5. Normative Safety Requirements Specification (`SR-1` .. `SR-14`)

### SR-1: CPU General-Purpose & CSR Register Integrity
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `1.1` (CPU — Registers)** | **Controlled Fault**: *Stuck-at for DC fault* | **Measure**: *Periodic self-test using static memory test (`H.2.16.5`)*
- **Requirement Definition**: Both the LP RISC-V safety companion and the HP RISC-V application processor shall verify the integrity of general-purpose CPU registers (`x1`–`x31`) and Control and Status Registers (CSRs: `mtvec`, `mscratch`, `mepc`, `mcause`, `mtval`, `mexstatus`, `mhint`) against stuck-at and coupling faults using complementary `0xAAAAAAAA` / `0x55555555` patterns.
- **Implementation**: LP companion runs `bist_cpu_regs_test()` and `bist_cpu_csr_regs_test()` at post-boot and runtime; HDA executes `BIST_HD_AUDIT_CPU` and `BIST_HD_AUDIT_CSR` on `DIAG_REQ`.

### SR-2: Invariable Memory Integrity (Program Code & Read-Only Data)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `4.1` (Invariable memory)** | **Controlled Fault**: *All single bit faults* | **Measure**: *Periodic modified checksum (`H.2.19.3.1`)*
- **Requirement Definition**: Invariable executable code (`.text`) and read-only constant data (`.rodata`) of the LP safety companion shall be verified prior to entering normal supervision using an IEEE 802.3 CRC-32 (`0x04C11DB7`) compared against a post-build injected golden signature (`bist_add_crc_postbuild` + `bist_flash_test()`, `BIST_HD_BIT_FLASH`).

### SR-3: Variable Memory (SRAM) & Addressing Integrity + DMA Bus-Master Quiescing
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `4.2` (Variable memory) & Component `4.3` (Addressing)** | **Controlled Fault**: *DC fault, soft/coupling faults, and stuck-at address lines* | **Measure**: *Periodic static memory test (`H.2.19.6` March-X / March-A)*
- **Requirement Definition**: Volatile SRAM used by the LP safety companion and the HP host processor (`_heap_start`..`_bist_hp_ram_end`) shall be tested for stuck-at, transition, coupling, and address-decoder faults at startup (`March-X` on LP) and periodically during runtime (windowed `March-A` on LP; full-span `March-A` via `BIST_HD_AUDIT_RAM` on HP). During HP `BIST_HD_AUDIT_RAM`, all non-CPU hardware DMA bus masters (`MODEM_SYSCON` Wi-Fi/BLE MAC & Baseband DMA and `PCR` AHB GDMA) shall be clock-gated (`__wrap_bist_ram_test_march_a`) with saved register state stored in `.dram0.safe_ram`.

### SR-4: Stack Overflow & Underflow Sentinel Monitoring
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `4.2` (Variable memory) & Component `1.3` (Program counter)** | **Controlled Fault**: *Stack pointer corruption / stack frame overrun* | **Measure**: *Periodic static memory sentinel check (`H.2.19.6`) & Logical monitoring (`H.2.18.10.2`)*
- **Requirement Definition**: The LP safety companion stack boundary (`.dram0.overflow`) shall be initialized with deterministic canary words (`bist_cpu_stack_overflow_init()`) and verified on every runtime supervision cycle (`bist_cpu_stack_overflow_check()`, `BIST_HD_BIT_STACK`).

### SR-5: Temporal, Logical, Clock & Interrupt Host Supervision (LP WDT, Q&A, IRQ Latency & Checkpoints)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `1.3` (Program counter), Component `2` (Interrupt handling and execution), Component `3` (Clock), Component `5.1/5.2` (Internal data path), & Component `6.3` (External communication — timing)** | **Controlled Fault**: *Stuck-at PC; No interrupt or too frequent interrupt; Wrong frequency; Wrong data/address; Wrong point in time* | **Measure**: *Time-slot and logical monitoring (`H.2.18.10.4`, `H.2.18.10.2`), Protocol check (`H.2.18.14`), & CRC (`H.2.19.4.1`)*
- **Requirement Definition**: The LP safety companion shall supervise the execution liveness, interrupt responsiveness, and control-flow progression of the HP host processor using:
  1. Hardware **LP Watchdog Timer (`250 ms` timeout, `WDT_STAGE_ACTION_RESET_SYSTEM`)** fed only when all LP and HP checks pass.
  2. Tagged 4-word (`0xB5`) mailbox frames with monotonic 16-bit sequence numbers and keyed CRC-32 Q&A challenges (`BIST_HD_AUDIT_QA`, `50 ms` window).
  3. Interrupt latency budget enforcement (`BIST_HD_AUDIT_IRQ_LATENCY <= 25 ms`).
  4. Monotonic alive checkpoint deadline monitoring (`BIST_HD_AUDIT_CHECKPOINT`, `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=6`, `~1.06 s` total FTTI) alongside FFI-safe Dynamic Frequency Scaling (`160 MHz` active / `48 MHz` XTAL tickless `WFI`, `light_sleep_enable = false`).

### SR-6: Fail-Safe Digital Output Readback Verification (`GPIO4` Relay Coil)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `7.1` (Digital I/O)** | **Controlled Fault**: *Fault conditions specified in Clause `H.27.1.2` (pin shorted to GND/VDD, open circuit, IOMUX mismatch)* | **Measure**: *Output verification (`H.2.18.12`) & Plausibility check (`H.2.18.13`)*
- **Requirement Definition**: The relay actuator digital output (`CONFIG_CO2_RELAY_GPIO=4`) shall be wired in **De-Energize to Trip** polarity (`LOW = Safe State`, `HIGH = Energized/Normal`), configured as `GPIO_MODE_INPUT_OUTPUT` with internal pull-down enabled, verified `LOW` prior to energizing (`relay_actuator_self_test()`), and verified via physical pad readback (`gpio_get_level() == commanded_level`) on every control cycle (`relay_actuator_verify_readback()`).

### SR-7: Environmental & eCO2 Sensor Plausibility Diagnostics (`BME690`)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `7.2.1` (A/D converter) & Component `7.2.2` (Analog multiplexer / sensor)** | **Controlled Fault**: *Fault conditions specified in Clause `H.27.1.2` (sensor disconnect, heater open/short, out-of-range, stuck register)* | **Measure**: *Plausibility check (`H.2.18.13`) & Periodic self-test (`H.2.16.7`)*
- **Requirement Definition**: The ShuttleBoard-BME690 environmental and gas sensor (`SDA=GPIO2`, `SCL=GPIO3`, `BM_CS=GPIO10` HIGH, `BM_SDO=GPIO9` LOW) shall undergo continuous non-blocking communication, chip-ID (`0x61`), hotplate heater stability (`BME69X_GASM_VALID_MSK | BME69X_HEAT_STAB_MSK`), physical range (`T: -40..85 C`, `RH: 0..100%`, `P: 300..1100 hPa`, `Gas: 500..50M Ohm`), single-sample un-CRC'd I2C spike confirmation (`< 0.25x` gas step, `|dRH| > 15%`, or `|dT| > 5 C` verified on an immediate `1 s` re-read), and frozen-sample (`CONFIG_CO2_STUCK_SAMPLE_LIMIT=15`) plausibility checks (`co2_sensor_service()`), using adaptive forced-mode cadence with hysteresis (`3000 ms` in clean air `<= 520 ppm`, accelerating to `1000 ms` at `>= 700 ppm`).

### SR-8: Deterministic Process Hysteresis, Checkpoint Gating & Fault-Injection Verification
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `6.3` (Timing) & Component `7.1/7.2` (I/O Plausibility)** | **Controlled Fault**: *Contact chatter near trip point; unmonitored peripheral failure* | **Measure**: *Plausibility check (`H.2.18.13`) & Logical monitoring (`H.2.18.10.2`)*
- **Requirement Definition**: The supervised application controller (`main/app_controller.c`) shall evaluate eCO2 with deadband hysteresis (`Warning = 800 ppm`, `Alarm = 1000 ppm`, `Recovery <= 850 ppm`), gate `bist_hd_checkpoint_reached()` strictly on all peripheral and data integrity checks passing, and provide a hardware button long-press (`GPIO28 >= 2.5 s`) to inject checkpoint starvation and verify LP WDT fail-safe reset on hardware.

### SR-9: Freedom From Interference (FFI) Between QM HMI Display and Safety Loop
- **IEC 60730-1 Ed 5.1 Reference**: **Clause `H.11.12.7` (Freedom From Interference) & Table H.1 Component `6.3` (Timing)** | **Controlled Fault**: *QM UI task blocking safety loop, clamping shared `I2C_NUM_0`, or corrupting DMA buffers* | **Measure**: *Priority separation, bounded time-slot lock (`H.2.18.10.4`), & bus-health-guarded rail gating*
- **Requirement Definition**: The local HMI (`main/ui_dashboard.c`, `main/ui/*`) shall run at lower priority (`hmi_worker` priority `3`, `ESP-GSP` render task priority `4`, `buzzer_task` priority `4`) than the supervised safety control loop (`main_task` priority `10`), pass telemetry wait-free (`< 5 us` spinlock copy + notification) without mutex waits on `main_task`, allocate HMI runtime state and task stacks from PSRAM (`CONFIG_ESP_GSP_RENDER_TASK_STACK_PSRAM=y`) with a single `240x20` `esp_display_present` SPI draw stripe in `.dram0.safe_ram`, and keep the `I2S0` PDM TX codec closed (`esp_codec_dev_close`) whenever no alarm is active. After `CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC` (`20 s`) of inactivity in `APP_STATE_NORMAL`, `hmi_worker` shall quiesce ESP-GSP rendering and `CST816S` `I2C_NUM_0` touch polling (`esp_gsp_esp_lcd_pause()`), keeping `LCD_3V3` (`Q2`) at `3.3 V` with a pure-black IPS frame whenever `CST816S` is present on shared `I2C_NUM_0` (preventing delayed `CST816S` brownout SDA glitches on `BME690`) and gating `Q2` off only in headless mode (`!shared_i2c_touch`), waking non-blockingly (`0 ms` `vTaskDelay` on `main_task`, `esp_gsp_esp_lcd_resume_paused()` on `hmi_worker`) on `GPIO28` button press or any `WARNING` / `CO2_ALARM` / `PERIPH_FAULT`. The event log (`main/event_log.c`) operates in static RAM and persists snapshots asynchronously at priority `2` without writing NVS from the control loop or during fault states.

### SR-10: Freedom From Interference (FFI), Radio Power Management & Input Clamping for QM IIoT Cloud (`ESP RainMaker`)
- **IEC 60730-1 Ed 5.1 Reference**: **Clause `H.11.12.7` (FFI), Table H.1 Component `6.1` (External communication — data) & Component `6.3` (Timing)** | **Controlled Fault**: *Unauthorized remote relay actuation, unsafe threshold write, battery brownout sag, or network blocking* | **Measure**: *Plausibility check (`H.2.18.13`), TX current capping, & Time-slot isolation (`H.2.18.10.4`)*
- **Requirement Definition**: The ESP RainMaker IIoT subsystem (`main/iiot_rainmaker.c`) shall initialize Wi-Fi/BLE in a low-priority (`priority 2`) background task only after `app_controller_init()` completes, operate in `WIFI_PS_MIN_MODEM` with `14 dBm` max TX power (`CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=14`, `< 1C` peak on `200 mAh` LiPo) and disconnected STA modem sleep (`CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=y`), offload all MQTT operations to `esp_rmaker_work_queue_add_task()` (immediate `0 ms` reporting on state transitions, `>= 50 ppm` eCO2 delta, and `180 s` steady-state heartbeat), expose relay state as strictly read-only (`PROP_FLAG_READ`), and validate all remote threshold writes through `app_controller_set_thresholds()` (`450 <= warn <= 4000`, `600 <= alarm <= 4500`, `alarm >= warn + 150`).

### SR-11: One-Bit Redundancy / Complementary Shadow Storage for `.dram0.bss` Safety State (`PROD-GAP-7`)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `4.2` (Variable memory) & Component `5.1` (Data path)** | **Controlled Fault**: *Soft error or bit-flip in static `.dram0.bss` safety state variables* | **Measure**: *One-bit redundancy / complementary shadow storage (`H.2.19.4.2` / `H.2.18.15`)*
- **Requirement Definition**: Because static application variables in `.dram0.bss` reside below `_heap_start`, `app_controller` and `relay_actuator` shall maintain bitwise-inverted shadow copies (`~val`) of `state`, `app_fault_mask`, `warning_threshold_ppm`, `alarm_threshold_ppm`, `recovery_threshold_ppm`, and `s_commanded_energized`, verifying exact bitwise complementarity on every `app_controller_step()` cycle and entering `APP_STATE_PERIPH_FAULT` (`APP_FAULT_DATA_CORRUPTION`) on any mismatch.

### SR-12: Bounded I2C Transfer Timeout & Automatic Retry (`PROD-GAP-1`)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `5.1/5.2` (Data path) & Component `6.3` (External communication — timing)** | **Controlled Fault**: *Shared `I2C_NUM_0` bus contention from QM touch controller (`CST816S`)* | **Measure**: *Time-slot monitoring (`H.2.18.10.4`) & Transfer redundancy / retry (`H.2.18.2.2`)*
- **Requirement Definition**: The BME690 sensor driver (`main/co2_sensor.c`) shall execute all I2C register reads and writes with a bounded **`60 ms` timeout** (`i2c_master_transmit_receive(..., 60)`) instead of an unbounded `portMAX_DELAY` mutex wait, and shall automatically retry once after `2 ms` before declaring `CO2_SENSOR_FAULT_I2C_COMM`.

### SR-13: Runtime `15 us` Dark-Pulse Relay Diagnostic & Audible Buzzer `PA_CTL` Readback (`PROD-GAP-4`, `PROD-GAP-6`)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `7.1` (Digital I/O)** | **Controlled Fault**: *Post-boot external short between `GPIO4` and `VDD` (`3.3V`) or stuck buzzer enable (`GPIO1`)* | **Measure**: *Periodic test pattern (`H.2.16.7`) & Output verification (`H.2.18.12`)*
- **Requirement Definition**:
  1. While `GPIO4` is energized (`HIGH`), `relay_actuator_verify_readback()` shall periodically (every `CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC = 30 s`) execute a **`15 us` dark-pulse test** (`HIGH -> LOW -> wait 15 us -> verify gpio_get_level(GPIO4) == 0 -> restore HIGH`), detecting any post-boot short to `3.3V` directly on the `GPIO4` pad without dropping out an external relay armature.
  2. The audible alarm amplifier enable pin (`GPIO1` / `BSP_SPEAKER_EN`) shall be configured as `GPIO_MODE_INPUT_OUTPUT` and verified via `gpio_get_level()` during alarm states.

### SR-14: Bounded MOX Clean-Air Baseline Drift Floor (`PROD-GAP-2`)
- **IEC 60730-1 Ed 5.1 Reference**: **Table H.1, Component `7.2.2` (Sensor input plausibility)** | **Controlled Fault**: *Gradual multi-hour CO2 buildup masked by unbounded downward baseline tracking* | **Measure**: *Plausibility check (`H.2.18.13`)*
- **Requirement Definition**: The adaptive clean-air MOX resistance baseline (`gas_baseline_ohm` in `main/co2_sensor.c`) shall enforce a hard downward drift floor at **`78%` of the initial clean-air reference resistance** (`s_initial_clean_baseline_ohm`) and an absolute minimum floor of `15 kOhm`, preventing slow downward adaptation from masking a gradual hazardous CO2 accumulation.

---

## 6. Complete Normative Traceability Matrix (`SR-1` .. `SR-14`)

| Req ID | IEC 60730-1 Ed 5.1 Table H.1 Component | Normative Measure & Clause | Kconfig Symbol(s) | Source File(s) & Function(s) | Verification Method |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **SR-1** | **1.1** CPU — Registers | Periodic static memory test (**H.2.16.5**) | `CONFIG_ESP_BIST_CPU_REG_TEST`, `CONFIG_ESP_BIST_CPU_CSR_REG_TEST`, `CONFIG_ESP_BIST_HD_AUDIT_CPU`, `CONFIG_ESP_BIST_HD_AUDIT_CSR` | `main/ulp/main.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `LP:REG`, `LP:CSR`, `HP:CPU`, and `HP:CSR` badges are green on LCD and `PASS` in serial monitor. |
| **SR-2** | **4.1** Invariable memory | Periodic modified checksum (**H.2.19.3.1**) | `CONFIG_ESP_BIST_MEMORY_FLASH_TEST` | `main/ulp/CMakeLists.txt` (`bist_add_crc_postbuild`), `main/app_controller.c` | Verify `LP:CRC` badge is green on LCD and `FLASH_CRC : PASS` at post-boot. |
| **SR-3** | **4.2** Variable memory & **4.3** Addressing | Periodic March-X/A (**H.2.19.6**) + DMA clock gating | `CONFIG_ESP_BIST_MEMORY_RAM_TEST`, `CONFIG_ESP_BIST_HD_AUDIT_RAM=y`, `CONFIG_ESP_BIST_HD_RAM_PARTITION_SIZE=512` | `main/ulp/main.c`, `main/app_controller.c` (`__wrap_bist_ram_test_march_a`), `main/ui_dashboard.c` | Verify `LP:MAR` and `HP:RAM` badges are green on LCD while Wi-Fi 6, BLE, and SPI LCD are active. |
| **SR-4** | **4.2** Variable memory & **1.3** PC | Stack sentinel check (**H.2.19.6**, **H.2.18.10.2**) | `CONFIG_ESP_BIST_STACK_TEST` | `main/ulp/main.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `LP:STK` badge is green on LCD every runtime cycle. |
| **SR-5** | **1.3** PC, **2** Interrupts, **3** Clock, **5** Data path, **6.3** Timing | Time-slot & logical monitoring (**H.2.18.10.4**, **H.2.18.10.2**) | `CONFIG_ESP_BIST_WDT_TIMEOUT_US=250000`, `CONFIG_ESP_BIST_HD_AUDIT_QA`, `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=6`, `CONFIG_PM_ENABLE=y` | `main/ulp/main.c`, `main/main.c` (`configure_ffi_power_management`), `main/app_controller.c` | Verify `MBX:ACTIVE | QA/IRQ:OK` and incrementing `RX` / `CKPT` counters on LCD under `160/48 MHz` DFS; verify button long-press (2.5 s) fault injection triggers LP WDT reset within `~1.06 s`. |
| **SR-6** | **7.1** Digital I/O | Output verification (**H.2.18.12**) & Plausibility (**H.2.18.13**) | `CONFIG_CO2_RELAY_GPIO=4` | `main/relay_actuator.c`, `main/app_controller.c`, `main/ui_dashboard.c` | Verify `RELAY: CLOSED (1)` and `IO4:OK` on LCD in normal state, and fault lockout when `GPIO4` is shorted to `GND`. |
| **SR-7** | **7.2.1** A/D & **7.2.2** Sensor I/O | Plausibility check (**H.2.18.13**) | `CONFIG_CO2_I2C_SDA_GPIO=2`, `CONFIG_CO2_I2C_SCL_GPIO=3`, `CONFIG_CO2_LP_SAMPLE_PERIOD_MS=3000`, `CONFIG_CO2_SAMPLE_PERIOD_MS=1000`, `CONFIG_CO2_STUCK_SAMPLE_LIMIT=15` | `main/co2_sensor.c` (`co2_sensor_init`, `co2_sensor_service`, `validate_sample_plausibility`) | Verify `3 s` clean-air -> `1 s` elevated-CO2 sampling cadence and live `ppm`, `T`, `RH`, `G`, `IAQ`, and `SENS:OK` on LCD. |
| **SR-8** | **6.3** Timing & **7.1/7.2** I/O | Hysteresis plausibility (**H.2.18.13**) & Logical monitoring (**H.2.18.10.2**) | `CONFIG_CO2_WARNING_THRESHOLD_PPM=800`, `CONFIG_CO2_ALARM_THRESHOLD_PPM=1000`, `CONFIG_CO2_HYSTERESIS_PPM=150` | `main/app_controller.c` (`evaluate_co2_control_logic`, `dispatch_button_events`) | Breathe on sensor -> `CO2 ALARM - TRIP` at `>= 1000 ppm`, relay opens, recovers `<= 850 ppm`. |
| **SR-9** | **H.11.12.7** FFI & **6.3** Timing | Priority separation, wait-free handoff & FFI LCD sleep (**H.2.18.10.4**) | `CONFIG_SPIRAM=y`, `CONFIG_ESP_GSP_RENDER_TASK_STACK_PSRAM=y`, `CONFIG_CO2_LCD_IDLE_TIMEOUT_SEC=20` | `main/ui_dashboard.c` (`lcd_power_service`, `ui_dashboard_update`), `main/ui/ui_core.c`, `main/event_log.c` | Verify LCD sleeps after `20 s` in `NORMAL` (`BME690` `SENS:OK` preserved) and wakes non-blockingly on `GPIO28` press or `WARNING`/`ALARM`. |
| **SR-10** | **H.11.12.7** FFI & **6.1/6.3** Comm | Input clamping (**H.2.18.13**) & Async work queue (**H.2.18.10.4**) | `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=14`, `CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=y`, `CONFIG_CO2_IIOT_REPORT_PERIOD_SEC=180` | `main/iiot_rainmaker.c`, `main/app_controller.c` (`app_controller_set_thresholds`) | Verify `WIFI_PS_MIN_MODEM` stability across `BIST_HD_AUDIT_RAM`, instant push alerts on `CO2_ALARM`, batched `180 s` / delta reporting, and threshold clamping. |
| **SR-11** | **4.2** Variable memory & **5.1** Data path | One-bit redundancy / complementary shadow storage (**H.2.19.4.2**, **H.2.18.15**) | — | `main/app_controller.c` (`app_safety_shadow_t`, `verify_safety_shadow`), `main/relay_actuator.c` | Verify bitwise-inverted shadow check runs every cycle and trips `APP_FAULT_DATA_CORRUPTION` on mismatch. |
| **SR-12** | **5.1/5.2** Data path & **6.3** Timing | Bounded timeout (**H.2.18.10.4**), retry & bus probe (**H.2.18.2.2**) | — | `main/co2_sensor.c` (`bme690_i2c_read_bounded`, `bme690_i2c_write_bounded`, `co2_sensor_check_bus_health`) | Verify `60 ms` bounded BME690 I2C reads + `20 ms` `CHIP_ID` probe guarding `Q2` `LCD_3V3` gating on shared `I2C_NUM_0`. |
| **SR-13** | **7.1** Digital I/O | Periodic `15 us` dark-pulse test (**H.2.16.7**) & Output verification (**H.2.18.12**) | `CONFIG_CO2_RELAY_DARK_PULSE_PERIOD_SEC=30` | `main/relay_actuator.c` (`relay_actuator_run_dark_pulse_test`), `main/ui_dashboard.c` | Jumper `GPIO4` to `3.3V` (`VDD`) while relay is CLOSED -> dark-pulse test detects stuck-HIGH within 30 s and triggers safe state. |
| **SR-14** | **7.2.2** Sensor input | Plausibility drift floor (**H.2.18.13**) | — | `main/co2_sensor.c` (`compute_eco2_and_iaq`, `s_initial_clean_baseline_ohm`) | Verify `gas_baseline_ohm` never adapts below `78%` of the clean-air reference seed. |
