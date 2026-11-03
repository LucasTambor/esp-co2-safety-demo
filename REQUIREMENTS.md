# Functional Safety Specification & Requirements (`REQUIREMENTS.md`)

## 1. Purpose & Scope

This document defines the System Hazard Analysis and Functional Safety Requirements for the **Industrial IEC 60730 Class B CO2 Sensor & Fail-Safe Relay Actuator Demo** running on the **ESP-SensairShuttle (`ESP32-C5-WROOM-1-N16R8`)** development platform.

The system follows the **IEC 60730-1 Annex H (Class B)** functional safety standard for automatic electrical controls. It uses an asymmetric dual-core supervision architecture:
- **LP-Core (Low-Power RISC-V Co-Processor)**: Operates as the **Safety Companion**. It executes deterministic self-tests (LP BIST), owns the hardware **LP Watchdog Timer (LP WDT)**, challenges and audits the HP host processor via the Host Diagnostics protocol, and owns the system fail-safe reset decision.
- **HP-Core (High-Performance 240 MHz RISC-V Processor)**: Operates as the **QM Host Application + Host Diagnostic Agent (HDA)**. It executes the application control loop while servicing Q&A challenges, alive checkpoints, and non-destructive HP hardware catalog audits (`CPU`, `CSR`, `RAM`) requested by the LP companion.

---

## 2. System Hazard Analysis

| Hazard ID | Potential Hazard / Failure Mode | Root Cause Examples | IEC 60730 Annex H Clause | System Safe State & Mitigation |
| :--- | :--- | :--- | :--- | :--- |
| **HAZ-1** | Undetected corruption of CPU general-purpose registers or Control/Status Registers (CSRs) leading to wrong control branch or threshold calculation | Stuck-at fault, soft error (SEU), silicon degradation in LP or HP RISC-V core | **H.2.16.5** (CPU Register test) | Execute Post-Boot and Runtime CPU register & CSR pattern tests on both LP companion and HP host; de-energize actuator and reset via LP WDT on mismatch. |
| **HAZ-2** | Firmware code or constant table corruption in non-volatile memory | Flash bit-rot, incomplete programming, read-path fault | **H.2.19.3.1** (Invariant memory check via CRC) | Compute CRC-32 (`0x04C11DB7`) over `.flash.text` and `.flash.rodata` at build time (`bist_add_crc_postbuild`) and verify at post-boot (`bist_flash_test`). |
| **HAZ-3** | Silent corruption of safety state variables, stack frames, or mailbox buffers in volatile SRAM | Stuck-at, transition, or coupling faults in LP SRAM or HP internal SRAM | **H.2.19.6** (Variable memory check: March X / March A / Abraham) | Run full March X + Abraham test at boot and windowed non-destructive March A + Abraham tests at runtime across LP SRAM and HP internal SRAM (`_bist_hd_ram_start`..`_bist_hd_ram_end`). |
| **HAZ-4** | Stack overflow corrupting adjacent `.bss`/`.data` memory | Unbounded recursion, unexpected ISR nesting, excessive local allocation | **H.2.19.6 / H.2.18** | Place deterministic canary words at stack boundaries (`bist_cpu_stack_overflow_init`) and verify integrity every runtime cycle (`bist_cpu_stack_overflow_check`). |
| **HAZ-5** | HP host processor hang, task starvation, priority inversion, or runaway execution | RTOS deadlock, infinite loop, ISR storm, clock glitch | **H.2.18.10.4** (Windowed watchdog, logical monitoring, temporal supervision) | LP companion challenges HP agent via deterministic Q&A (`BIST_HD_AUDIT_QA`), enforces IRQ latency budget (`<= 5000 us`), verifies monotonic alive checkpoints (`BIST_HD_AUDIT_CHECKPOINT`), and withholds LP WDT feed (`50 ms` timeout) on any violation. |

---

## 3. Safety Requirements Specification (Iteration 1: Foundation & ESP-BIST)

### SR-1: CPU & CSR Register Integrity (IEC 60730 H.2.16.5)
- **Description**: Both the LP RISC-V safety companion and the HP RISC-V application processor shall verify the integrity of general-purpose CPU registers (`x1`–`x31`) and Control and Status Registers (CSRs) against stuck-at and coupling faults.
- **Implementation**:
  - **LP Core**: Executes `bist_cpu_regs_test()` (`BIST_HD_BIT_CPU_REG`) and `bist_cpu_csr_regs_test()` (`BIST_HD_BIT_CPU_CSR`) during `bist_hd_companion_init()` (post-boot) and every `bist_hd_companion_loop()` iteration (runtime).
  - **HP Core**: Executes non-destructive CPU and CSR catalog audits (`BIST_HD_AUDIT_CPU`, `BIST_HD_AUDIT_CSR`) upon receiving `BIST_HD_MSG_DIAG_REQ` from the LP companion.
- **Fault Reaction**: If any register test returns `BIST_ESP_CPU_TEST_ERR` or `BIST_ESP_CSR_TEST_ERR`, the LP companion invokes `bist_hd_safe_state()`, notifies the host (`BIST_HD_MSG_SAFE_STATE_NOTIFY`), and withholds LP WDT feeding.

### SR-2: Non-Volatile Program & Constant Integrity (IEC 60730 H.2.19.3.1)
- **Description**: Invariant code (`.flash.text`) and read-only data (`.flash.rodata`) of the LP safety companion shall be verified prior to entering normal supervision.
- **Implementation**:
  - Build-time post-processing (`bist_add_crc_postbuild` in `main/ulp/CMakeLists.txt`) computes IEEE 802.3 CRC-32 checksums and embeds them into the `.bist_crc_placeholder` section of `ulp_co2_safety.bin`.
  - Post-boot execution of `bist_flash_test()` recomputes the CRC-32 over `_text_start`..`_text_end` and `_rodata_start`..`_rodata_end` and sets `BIST_HD_BIT_FLASH` in the post-boot status mask.
- **Fault Reaction**: If the computed CRC-32 does not match the stored reference, `bist_hd_companion_init()` aborts before normal operation and enters `bist_hd_safe_state()`.

### SR-3: Volatile Memory (SRAM) Integrity (IEC 60730 H.2.19.6)
- **Description**: Static RAM used by the LP safety companion and HP host processor shall be tested for stuck-at, transition, and coupling faults both at startup and periodically during runtime without corrupting live application state.
- **Implementation**:
  - **LP Core Post-Boot**: Runs full `bist_ram_test_march_x()` (`BIST_HD_BIT_RAM_X`) and `bist_ram_test_abraham_full()` (`BIST_HD_BIT_ABRAHAM`) over `.safe_ram`.
  - **LP Core Runtime**: Runs windowed non-destructive `bist_ram_test_march_a()` (`BIST_HD_BIT_RAM_A`) and `bist_ram_test_abraham()` (`BIST_HD_BIT_ABRAHAM`) in 64-word (`256 B`) partitions (`CONFIG_ESP_BIST_RAM_PARTITION_SIZE=64`) backed up to `.bist_ram_test_buf`.
  - **HP Core Runtime**: Runs windowed non-destructive March-A (`BIST_HD_AUDIT_RAM`) across HP internal SRAM (`_bist_hd_ram_start`..`_bist_hd_ram_end`) with interrupts masked only for the duration of each 64-word window.
- **Fault Reaction**: Any RAM test mismatch causes the LP companion to enter `bist_hd_safe_state()` and trigger an LP WDT hardware reset.

### SR-4: Stack Overflow Detection (IEC 60730 H.2.19.6 / H.2.18)
- **Description**: The LP safety companion stack shall be monitored continuously for overflow or underflow.
- **Implementation**:
  - `bist_cpu_stack_overflow_init()` writes magic sentinel values at the stack boundary during `bist_hd_companion_init()`.
  - `bist_cpu_stack_overflow_check()` verifies the sentinel words on every runtime iteration (`BIST_HD_BIT_STACK`).
- **Fault Reaction**: Stack sentinel corruption clears `BIST_HD_BIT_STACK`, causing `bist_hd_companion_loop()` to enter `bist_hd_safe_state()`.

### SR-5: Temporal & Logical Host Supervision — LP WDT, Q&A, IRQ Latency & Checkpoints (IEC 60730 H.2.18.10.4)
- **Description**: The LP safety companion shall supervise the execution liveness, interrupt responsiveness, and control-flow progression of the HP host processor.
- **Implementation**:
  - **LP Watchdog Timer (`CONFIG_ESP_BIST_WDT_TIMEOUT_US=50000`)**: Hardware LP WDT configured with a `50 ms` timeout. Only the LP companion feeds `lp_wdt_feed()`.
  - **Q&A Challenge/Response (`CONFIG_ESP_BIST_HD_AUDIT_QA=y`)**: Every runtime loop, the LP companion issues a pseudo-random 32-bit challenge (`BIST_HD_MSG_CHALLENGE`). The HP agent must compute the keyed mixing function `bist_hd_challenge_answer(challenge, seq)` and reply (`BIST_HD_MSG_ANSWER`) within the challenge window (`10 ms`).
  - **Interrupt Latency Audit (`CONFIG_ESP_BIST_HD_AUDIT_IRQ_LATENCY=y`)**: The round-trip Q&A response time is measured against `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US=5000` (`5 ms`).
  - **Alive Checkpoints (`CONFIG_ESP_BIST_HD_AUDIT_CHECKPOINT=y`)**: The HP main supervision loop calls `bist_hd_checkpoint_reached()`. The LP companion verifies strictly monotonic sequence progression within `CONFIG_ESP_BIST_HD_CHECKPOINT_PERIOD_LOOPS=3` companion loops.
- **Fault Reaction**: Any missed or out-of-order checkpoint, wrong or late Q&A answer, exceeded IRQ latency budget, or failed `DIAG_REQ` audit causes the LP companion to invoke `bist_hd_safe_state()` and stop feeding the LP WDT, resetting the SoC within `50 ms`.

---

## 4. Traceability Summary (Iteration 1)

| Requirement ID | IEC 60730 Clause | Kconfig Symbol(s) | Source File(s) & Function(s) | Verification Method |
| :--- | :--- | :--- | :--- | :--- |
| **SR-1** | H.2.16.5 | `CONFIG_ESP_BIST_CPU_REG_TEST`, `CONFIG_ESP_BIST_CPU_CSR_REG_TEST`, `CONFIG_ESP_BIST_HD_AUDIT_CPU`, `CONFIG_ESP_BIST_HD_AUDIT_CSR` | `main/ulp/main.c` (`bist_hd_companion_init`, `bist_hd_companion_loop`), `main/main.c` (`verify_postboot_bist`, `check_hp_audits`) | Verify `CPU_REG : PASS`, `CPU_CSR : PASS`, and `HP Audits: PASS [CPU=PASS, CSR=PASS]` in serial monitor. |
| **SR-2** | H.2.19.3.1 | `CONFIG_ESP_BIST_MEMORY_FLASH_TEST` | `main/ulp/CMakeLists.txt` (`bist_add_crc_postbuild`), `main/main.c` (`verify_postboot_bist`) | Verify build injects CRC32 into `ulp_co2_safety.bin` and serial log prints `FLASH_CRC : PASS`. |
| **SR-3** | H.2.19.6 | `CONFIG_ESP_BIST_MEMORY_RAM_TEST`, `CONFIG_ESP_BIST_RAM_PARTITION_SIZE=64`, `CONFIG_ESP_BIST_HD_AUDIT_RAM` | `main/ulp/main.c`, `main/main.c` (`verify_postboot_bist`, `log_runtime_bist`, `check_hp_audits`) | Verify `RAM_MARCH_X: PASS`, `RAM_ABRAHAM: PASS`, runtime `MARCH_A=OK ABRAHAM=OK`, and `RAM=PASS`. |
| **SR-4** | H.2.19.6 / H.2.18 | `CONFIG_ESP_BIST_STACK_TEST` | `main/ulp/main.c`, `main/main.c` (`log_runtime_bist`) | Verify runtime `STACK=OK` in every logged runtime supervision cycle. |
| **SR-5** | H.2.18.10.4 | `CONFIG_ESP_BIST_WDT_TIMEOUT_US=50000`, `CONFIG_ESP_BIST_HD_AUDIT_QA`, `CONFIG_ESP_BIST_HD_AUDIT_CHECKPOINT`, `CONFIG_ESP_BIST_HD_AUDIT_IRQ_LATENCY` | `main/ulp/main.c` (`bist_hd_safe_state`), `main/main.c` (`bist_hd_agent_start`, `bist_hd_checkpoint_reached`) | Verify continuous runtime loops execute without `safe_state` or LP WDT resets. |
