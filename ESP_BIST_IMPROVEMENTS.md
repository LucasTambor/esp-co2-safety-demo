# ESP-BIST Library Improvement Proposals & Upstream Roadmap (`ESP_BIST_IMPROVEMENTS.md`)

- **Target Component**: `espressif/esp-bist` (`>= 2.0.0-rc.1`)
- **Affected Subsystems**: Host Diagnostics (`src/bist/host/`, `src/bist/companion/`, `src/bist/ld/`) & Core STL (`src/bist/core/`, `src/bist/Kconfig`)
- **Target SoCs**: `ESP32-C5`, `ESP32-C6`, `ESP32-P4`, `ESP32-H2`
- **Standard Reference**: IEC 60730-1 Annex H, Table H.1 (*Class B Control Functions*) & Freedom From Interference (FFI)

---

## Overview of Proposed Improvements (`IMP-1` .. `IMP-11`)

| ID | Priority | Area | Summary | IEC 60730-1 Clause |
| :--- | :---: | :--- | :--- | :--- |
| **`IMP-1`** | **P0 (Validated)** | `BIST_HD_AUDIT_RAM` | Do not gate `CLK_WIFIMAC_EN`. March free internal-heap blocks only. In-use Wi-Fi DMA buffers stay with the driver. The victim is the in-flight transaction | H.2.19.6 / FFI |
| **`IMP-2`** | **P0** | Linker / `BIST_HD_AUDIT_RAM` | Expand HP RAM March span (`hd_ram_idf_span.ld.in`) to cover `.dram0.data`, `.dram0.bss`, `.sbss`, and upper SRAM heap regions | H.2.19.6 |
| **`IMP-3`** | **P1** | `bist_ram.c` | Register-only self-test of `.dram0.safe_ram` (`backup_chunk[]` & `ram_test_stack[]`) prior to marching live RAM | H.2.19.6 |
| **`IMP-4`** | **P1** | `bist_ram.c` / `bist_hd_audits.c` | March free heap in 2 KB slices on the safe stack. No modem clock gate. One gap after the walk drops the agent below the Wi-Fi task | H.2.18.10.4 / FFI |
| **`IMP-5`** | **P1** | `src/bist/Kconfig` | Gate `CONFIG_ESP_BIST_CPU_INSTRUCTION_TEST` out of OS-integrated Class B builds (`depends on !IDF_ESP_BIST_COMPONENT`) and enable `bist_pc_test()` (`H.2.18.10.2`) for LP companion | H.2.18.10.2 |
| **`IMP-6`** | **P1** | `bist_flash.c` / `BIST_HD_AUDIT_FLASH` | Add periodic runtime CRC-32 for LP `.text`/`.rodata` and implement `BIST_HD_AUDIT_FLASH` for HP `.iram0.text` & Flash XIP | H.2.19.3.1 |
| **`IMP-7`** | **P2** | `bist_cpu_csr_regs.c` | Non-destructive golden CRC-32 readback verification of locked PMP & PMA CSRs in `BIST_HD_AUDIT_CSR` | H.2.16.5 / FFI |
| **`IMP-8`** | **P2** | `BIST_HD_AUDIT_CLOCK` | Cross-core reciprocal clock drift audit comparing LP `RTC_SLOW_CLK` against HP `48 MHz XTAL_CLK` (`SYSTIMER`) | H.2.18.10.1 |
| **`IMP-9`** | **P2** | `BIST_HD_AUDIT_STACK` / `GPIO` / `DUAL_CHANNEL` | Implement HP FreeRTOS task stack watermark/canary audit and LP_IO redundant safe-state actuator cut-off | H.2.19.6 / H.2.16.7 |
| **`IMP-10`** | **P2** | `bist_ram.c` / `BIST_HD_AUDIT_RAM` | Add windowed Abraham coupling-fault RAM audit (`bist_ram_test_abraham()`) to `BIST_HD_AUDIT_RAM` and upper-bound IRQ storm counter to `BIST_HD_AUDIT_IRQ_LATENCY` | H.2.19.6 / H.2.18.10.4 |
| **`IMP-11`** | **P0** | `bist_hd_companion.c` / `bist_hd_comp_port_idf.c` / `LP_APM` | Bounded LP mailbox TX timeout, `LP_WDT` tamper/disarm recovery in `bist_hd_safe_state()`, LP-autonomous handling of HP `SW_CPU` resets, and hardware `LP_APM` / `LP_TEE` protection blocking HP from resetting/modifying LP | H.2.16.5 / H.2.18.10.4 / FFI |

---

## `IMP-1`: Hardware DMA Bus-Master Quiescing for Live HP RAM Audit (`BIST_HD_AUDIT_RAM`)

### 1.1 Problem Statement
In `espressif/esp-bist`, the Host Diagnostics RAM Audit (`BIST_HD_AUDIT_RAM`) executes a destructive-with-restore **March-A** memory test (`bist_ram_test_march_a()`) over the live High-Performance (HP) internal SRAM span (`[_bist_hp_ram_start, _bist_hp_ram_end)`).

The failure on a running system is a damaged hardware transaction, not a bad March A result. SPI LCD, I2S, and Wi-Fi/BLE DMA keep descriptors and payloads in this span. The march fills that memory with `0x00000000` / `0xFFFFFFFF` and then writes the pre-test snapshot back, so the transfer resumes on memory that no longer matches what the peripheral wrote. `bist_hd_platform_irq_lock()` already masks CPU interrupts for the whole call. That mask does not stop a bus master, and it stops the completion ISR from finishing the transfer.

Currently, `bist_hd_audit_handle_diag()` in `src/bist/host/bist_hd_audits.c` protects the March-A execution using only OS scheduler preemption locking and CPU interrupt masking:

```c
#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
    case BIST_HD_AUDIT_RAM: {
        uint32_t irq_key;

        bist_hd_platform_preempt_lock();
        irq_key = bist_hd_platform_irq_lock();
        status = status_from_bist(bist_ram_test_march_a());
        bist_hd_platform_irq_unlock(irq_key);
        bist_hd_platform_preempt_unlock();
        break;
    }
#endif
```

`bist_hd_platform_preempt_lock()` suspends the scheduler and `bist_hd_platform_irq_lock()` masks CPU interrupts. Neither call switches `sp`. The March A implementation does that, onto `.dram0.safe_ram`, because the task stack is inside the span. Those two locks do not stop a non-CPU DMA bus master.

Even when external PSRAM (`CONFIG_SPIRAM=y`) is enabled, three classes of DMA structures **must** remain in internal SRAM (`_heap_start.._end`) due to silicon bus architecture constraints:
1. **Wi-Fi MAC & Baseband DMA (`libpp.a` / `libnet80211.a`)**: Only addresses internal SRAM (`0x40800000`–`0x4085FFFF`).
2. **BLE Link-Layer Controller Baseband DMA (`bt_osi_mem_malloc_internal`)**: Allocates strictly via `MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA`.
3. **General AHB GDMA Linked-List Descriptors (`gdma_link.c`)**: On `ESP32-C5` and `ESP32-C6` (which lack `SOC_NON_CACHEABLE_OFFSET_PSRAM`), all `gdma_link_list_item_t` nodes reside in internal SRAM.

### 1.2 How a Full-Span March Damages an In-Flight Transaction

| Failure Mode | Hardware Mechanism | Observed Symptom |
| :--- | :--- | :--- |
| **FM-1: Corrupted DMA Descriptor Pointer Fetch** | While a chunk containing a live `lldesc_t` / `gdma_link_list_item_t` is temporarily filled with `0xFFFFFFFF` (Step 2 of March-A), an active GDMA, Wi-Fi MAC, or BLE baseband channel fetches the next descriptor address (`0xFFFFFFFF`). | Immediate bus error, peripheral state machine lockup, or unhandled hardware fault (system halt). |
| **FM-2: False-Positive March-A Readback Mismatch** | While a chunk containing an active Wi-Fi RX buffer or BLE ACL buffer is filled with `0x00000000` or `0xFFFFFFFF`, an incoming radio packet is written into that buffer by the MAC DMA engine before Step 2 or Step 3 readback completes. | `start_addr[offset + i]` no longer equals `0x00000000` or `0xFFFFFFFF`; `march_a_impl()` returns `BIST_ESP_RAM_TEST_ERR`, causing the LP Safety Companion to enter `bist_hd_safe_state()` and trigger an LP WDT reset. |
| **FM-3: Lost DMA Completion / Stale Buffer Restore** | A DMA engine updates a descriptor `owner` bit or writes payload bytes into a chunk after `backup_chunk[i] = start_addr[offset + i]` was already copied; at `restore_a:`, the CPU overwrites the new DMA data with the stale `backup_chunk[]` snapshot. | Corrupted network frames, dropped Wi-Fi/BLE connections, or stalled SPI/I2S DMA queues. |

### 1.3 Requirements (`REQ-BIST-DMA-1` .. `REQ-BIST-DMA-3`)
1. **REQ-BIST-DMA-1 (Do Not Stop a Live MAC)**: `CLK_WIFIMAC_EN` and `CLK_WIFI_APB_EN` **shall not** be cleared while a STA is associated. On ESP32-C5 that clock stop misses beacons until `bcn_timeout`, and restoring the bit does not repair the beacon state. SPI2, I2S, GDMA, baseband (`clk_wifibb_*`), and RF clocks **shall not** be gated either. No `PCR_*_RST_EN`.
2. **REQ-BIST-DMA-2 (Do Not March an In-Use Block)**: A partition that overlaps an in-use internal-heap block **shall** be skipped. Wi-Fi RX/TX comes from `calloc_internal_wrapper()` (`MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL`) and lives in the march span while the driver holds it. Free blocks have no DMA owner and **shall** be marched in place: backup, write `0`, read `0`, write `0xFFFFFFFF`, read it, restore.
3. **REQ-BIST-DMA-3 (Safe Stack and Backup)**: The backup words and the march stack **shall** live in `.dram0.safe_ram`, below `_bist_hp_ram_start`. `sp` moves there only after `esp_hw_stack_guard_monitor_stop()`. The guard interrupt is not masked by `portDISABLE_INTERRUPTS()`, and a context switch arms it again on the task stack.

### 1.4 Rejected Clock-Gate Sequence

The sequence and the `bist_hd_platform_dma_quiesce()` sample below were run on ESP32-C5 and rejected. Clearing `CLK_WIFIMAC_EN` for each chunk, including with `WIFI_PS_NONE` and with baseband and RF left on, produced `wifi:bcn_timeout,ap_probe_send_start` and `state: run -> init`. The association then dropped and MQTT/DNS failed. The working rule is §1.3 and `IMP-4`. This sample is kept so the mask bits are not reused.

```mermaid
sequenceDiagram
    participant Comp as LP Safety Companion
    participant HDA as HP Host Diagnostic Agent
    participant Plat as bist_hd_platform_dma_quiesce/resume
    participant HW as MODEM_SYSCON Registers
    participant March as one_partition

    Comp->>HDA: BIST_HD_MSG_DIAG_REQ (BIST_HD_AUDIT_RAM)
    loop Each 2 KB partition
        HDA->>HDA: irq_lock
        alt SPI2_I2S_or_GDMA_still_busy
            HDA->>HDA: irq_unlock and retry this partition
        else Idle
            HDA->>Plat: bist_hd_platform_dma_quiesce()
            Plat->>HW: Save MODEM_SYSCON_CLK_CONF* to .dram0.safe_ram
            Plat->>HW: Clear Wi-Fi/BLE MAC clocks only
            Plat->>HW: fence iorw, iorw + 4x nop
            HDA->>March: march and restore this partition
            HDA->>Plat: bist_hd_platform_dma_resume()
            Plat->>HW: Restore MODEM_SYSCON clocks
            HDA->>HDA: irq_unlock
        end
    end
    HDA->>Comp: BIST_HD_MSG_DIAG_RSP (BIST_HD_STATUS_OK)
```

SPI2, I2S, and GDMA clocks stay on. The full-span sample that cleared `PCR_GDMA_CLK_EN`, `PCR_SPI2_CLKM_EN`, and `PCR_I2S_TX_CLKM_EN` after the wait expired is retired. That path froze a transfer that had not finished.

In `src/bist/host/idf/bist_hd_platform_idf.c`:
```c
#if defined(CONFIG_ESP_BIST_HD_AUDIT_RAM) && (defined(CONFIG_IDF_TARGET_ESP32C5) || defined(CONFIG_IDF_TARGET_ESP32C6))
#include "soc/soc.h"
#include "soc/pcr_reg.h"
#include "soc/spi_reg.h"
#include "soc/sha_reg.h"
#include "soc/aes_reg.h"
#include "soc/i2s_reg.h"
#include "modem/reg_base.h"
#include "modem/modem_syscon_reg.h"

static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf1;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_fo;

#define BIST_MODEM_CLK_CONF_GATE_MASK  \
    (MODEM_SYSCON_CLK_DATA_DUMP_EN     | \
     MODEM_SYSCON_CLK_MODEM_SEC_EN     | \
     MODEM_SYSCON_CLK_MODEM_SEC_APB_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_BAH_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_CCM_EN | \
     MODEM_SYSCON_CLK_MODEM_SEC_ECB_EN | \
     MODEM_SYSCON_CLK_ZBMAC_EN         | \
     MODEM_SYSCON_CLK_ZB_APB_EN        | \
     MODEM_SYSCON_CLK_ETM_EN)

/* Only gate MAC/APB DMA clocks (WIFIMAC, WIFI_APB, BTMAC, BT_APB) that master AHB
 * DMA transfers to HP SRAM; keep PHY Baseband (clk_wifibb_*, CLK_BTBB_EN) and RF
 * Front-End (CLK_FE_*) synchronized so 802.11ax CCA/TX state never locks up. */
#define BIST_MODEM_CLK_CONF1_GATE_MASK \
    (MODEM_SYSCON_CLK_BTMAC_EN         | \
     MODEM_SYSCON_CLK_BT_APB_EN        | \
     MODEM_SYSCON_CLK_WIFI_APB_EN      | \
     MODEM_SYSCON_CLK_WIFIMAC_EN)

/* Returns false when SPI2, I2S, or GDMA is still in a transaction.
 * Caller unlocks and retries the same partition. Clocks stay on. */
IRAM_ATTR bool bist_hd_platform_dma_quiesce(void)
{
    uint32_t hw_wait_guard = 250000U;
    while (--hw_wait_guard > 0U) {
        bool spi_busy = ((REG_READ(PCR_SPI2_CONF_REG) & PCR_SPI2_CLK_EN) != 0U) &&
                        ((REG_READ(SPI_CMD_REG(2)) & SPI_USR) != 0U);
        bool sha_busy = ((REG_READ(PCR_SHA_CONF_REG) & PCR_SHA_CLK_EN) != 0U) &&
                        (REG_READ(SHA_BUSY_REG) != 0U);
        bool aes_busy = ((REG_READ(PCR_AES_CONF_REG) & PCR_AES_CLK_EN) != 0U) &&
                        ((REG_READ(AES_STATE_REG) & AES_STATE) == 1U);
        bool i2s_busy = ((REG_READ(PCR_I2S_CONF_REG) & PCR_I2S_CLK_EN) != 0U) &&
                        ((REG_READ(I2S_STATE_REG(0)) & I2S_TX_IDLE) == 0U);
        if (!spi_busy && !sha_busy && !aes_busy && !i2s_busy) {
            break;
        }
        __asm__ volatile("nop");
    }
    if (hw_wait_guard == 0U) {
        return false;
    }

    s_saved_modem_clk_fo    = REG_READ(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG);
    s_saved_modem_clk_conf  = REG_READ(MODEM_SYSCON_CLK_CONF_REG);
    s_saved_modem_clk_conf1 = REG_READ(MODEM_SYSCON_CLK_CONF1_REG);

    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, 0U);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,
              s_saved_modem_clk_conf1 & ~BIST_MODEM_CLK_CONF1_GATE_MASK);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,
              s_saved_modem_clk_conf & ~BIST_MODEM_CLK_CONF_GATE_MASK);

    __asm__ volatile("fence iorw, iorw\n"
                     "nop\n"
                     "nop\n"
                     "nop\n"
                     "nop\n" ::: "memory");
    return true;
}

IRAM_ATTR void bist_hd_platform_dma_resume(void)
{
    __asm__ volatile("fence iorw, iorw" ::: "memory");

    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,          s_saved_modem_clk_conf);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,         s_saved_modem_clk_conf1);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, s_saved_modem_clk_fo);
}
#endif
```

### 1.5 Hardware Validation Pitfalls: `WIFIMAC` vs. `WIFIBB` Clock Gating & Wi-Fi Modem Power Save (`WIFI_PS_NONE`)

During Wi-Fi 6 (`802.11ax`, 2.4 GHz and 5 GHz) plus ESP RainMaker on ESP32-C5, two clock-gate experiments failed. Neither result is a recipe for `bist_hd_platform_dma_quiesce()`. The working audit does not gate modem clocks.

1. **Pitfall 1 — Gating PHY Baseband Clocks (`0x1FFU` `clk_wifibb_*` / `CLK_BTBB_EN`) While RF Front-End (`CLK_FE_*`) Is Active Causes TX Queue Lockup**:
   - **Symptom**: After ~60–80 seconds of active Wi-Fi traffic with `WIFI_PS_NONE`, outbound TCP/TLS writes (`mqtt_client`) and UDP DNS queries (`getaddrinfo()`) begin failing with `errno = 119` (`EINPROGRESS` poll write timeout) and `202` (`EAI_FAIL`), even though `WIFI_EVENT_STA_DISCONNECTED` never fires and RX beacons continue to arrive.
   - **Root Cause**: In `MODEM_SYSCON_CLK_CONF1_REG` (`components/soc/esp32c5/include/modem/modem_syscon_reg.h:420-550`), only **`MODEM_SYSCON_CLK_WIFIMAC_EN` (`BIT(9)`)**, **`MODEM_SYSCON_CLK_WIFI_APB_EN` (`BIT(10)`)**, **`MODEM_SYSCON_CLK_BTMAC_EN` (`BIT(18)`)**, and **`MODEM_SYSCON_CLK_BT_APB_EN` (`BIT(16)`)** clock the MAC DMA engines that master AHB read/write transactions to internal HP SRAM (`0x40800000..0x4085FFFF`).
   - Bits `0..8` (`0x1FFU`, `clk_wifibb_22m/40m/44m/80m/40x/80x/40x1/80x1/160x1_en`) and `BIT(17)` (`clk_btbb_en`) clock the **PHY Baseband OFDM/HE signal processor**, which sits between the RF Front-End (`CLK_FE_ADC_EN` / `CLK_FE_DAC_EN`, bits `11..15`, `19..21`) and the MAC internal FIFO—the baseband has **no** DMA bus master port to HP SRAM.
   - Halting `clk_wifibb_*` for `10 ms` while `CLK_FE_*` remains clocked desynchronizes the 802.11ax Baseband Clear Channel Assessment (CCA) / TX state machine from the RF Front-End, permanently wedging the Wi-Fi hardware TX queue until the interface is reset.
   - **Result**: Leaving baseband and RF on does not make a MAC clock gate safe. `CLK_WIFIMAC_EN` itself is what the later STA run had to stop clearing. Do not gate `clk_wifibb_*` (`0x1FFU`) or `MODEM_SYSCON_CLK_BTBB_EN` either.

2. **Pitfall 2 — `WIFI_PS_MIN_MODEM` DTIM Beacon Timeouts Across Periodic `10 ms` IRQ/MAC-Clock Masking Windows**:
   - **Symptom**: When `WIFI_PS_MIN_MODEM` (`pm type: 1`) is active, the radio sleeps for ~85% of the time and wakes up only for a narrow window every `102.4 ms` (`DTIM = 1`) to receive the AP beacon. After ~7–8 minutes (`t = 460.8 s`), repeated overlaps between the `10 ms` `BIST_HD_AUDIT_RAM` critical section (`mstatus.MIE = 0` + `WIFIMAC` clock gated) and the narrow DTIM beacon window cause `wifi:bcn_timeout,ap_probe_send_start` followed by a temporary disassociation (`state: run -> init (0xc800)`), aborting open TLS sockets with `errno = 113` (`ECONNABORTED`).
   - **Result**: `WIFI_PS_NONE` is already set in the demo, and the STA still lost beacons once `CLK_WIFIMAC_EN` was cleared per chunk. `listen_interval` applies only to `WIFI_PS_MAX_MODEM` and would make the loss worse. `esp_wifi_set_inactive_time()` only delays the disconnect. The audit that stayed associated does not gate the MAC clock and does not write in-use heap blocks (`IMP-4`).

---

## `IMP-2`: Expand `BIST_HD_AUDIT_RAM` Linker Span to Cover `.dram0.data`, `.dram0.bss`, `.sbss`, and Upper SRAM Heap (`src/bist/ld/hd_ram_idf_span.ld.in`)

### Problem
In `src/bist/ld/hd_ram_idf_span.ld.in`, `_bist_hp_ram_start` is currently set to `_heap_start`:
```ld
_bist_hp_ram_start = _heap_start;
_bist_hp_ram_end = ORIGIN(sram_seg) + LENGTH(sram_seg);
```
Because `.dram0.data`, `.dram0.bss`, and `.sbss` (`~56.6 KB` on ESP-IDF) sit **below `_heap_start`**, all static C variables—including application safety state structures, FreeRTOS scheduler ready lists (`pxReadyTasksLists`), and `bist_hd_agent`'s own `s_audit[]` and `s_ckpt_pending_seq` variables—are **completely excluded from `BIST_HD_AUDIT_RAM`**! Furthermore, the `11 KiB` second internal SRAM heap region above the ROM bootloader reservation (`0x4085C5A0..0x4085F4F8` on `ESP32-C5`) lies above `ORIGIN(sram_seg) + LENGTH(sram_seg)` and is also untouchable by a single contiguous span.

### Proposed Solution
1. **Place `.dram0.safe_ram` at the End of `sram_seg` or in a Dedicated Sub-Span**:
   - In `src/bist/ld/hd_ram_idf.lf` and `src/bist/core/memory/bist_ram.c`, support a 2-span or skip-window march over `[ _data_start, _safe_ram_start )` and `[ _safe_ram_end, ORIGIN(sram_seg) + LENGTH(sram_seg) )` (plus the upper SRAM heap region `[ 0x4085C5A0, 0x4085F4F8 )`).
   - Specifically, in `march_a_impl()`, if a chunk overlaps `[_safe_ram_start, _safe_ram_end)`, skip that chunk. This allows setting:
     ```ld
     _bist_hp_ram_start = _data_start;
     ```
     so **100% of `.dram0.data`, `.dram0.bss`, `.sbss`, and the heap** is marched by `BIST_HD_AUDIT_RAM`.

---

## `IMP-3`: Register-Only Self-Test of `.dram0.safe_ram` (`backup_chunk` & `ram_test_stack`) Before Marching Live RAM

### Problem
Both the LP companion and the HP agent rely on `backup_chunk[]` and `ram_test_stack[]` in `.dram0.safe_ram` to hold backed-up live RAM words during `bist_ram_test_march_x()`, `bist_ram_test_march_a()`, and `bist_ram_test_abraham()`. However, `.dram0.safe_ram` itself is **never tested**. If a bit in `backup_chunk[i]` has a stuck-at fault, `march_a_impl()` will copy intact live RAM into `backup_chunk[]`, pass the March-A test on the live RAM, and then **corrupt every single partition of live RAM** when restoring from `backup_chunk[]`!

### Proposed Solution
Add a small inline-assembly, register-only (`t0`–`t4`) March-X self-test function `bist_safe_ram_self_test()` at the entry of `bist_ram_test_march_a()` and `bist_ram_test_march_x()` **before** `run_on_safe_stack()` switches `sp` to `ram_test_stack`:
- Since `backup_chunk[]` and `ram_test_stack[]` hold no live data prior to entering `run_on_safe_stack()`, they can be destructively marched directly in-place without needing a secondary backup buffer.

---

## `IMP-4`: One-Partition March A Window (`bist_ram.c` / `bist_hd_audits.c`)

### Problem
One `BIST_HD_AUDIT_RAM` `DIAG_REQ` marches the whole HP SRAM span inside a single `bist_hd_platform_irq_lock()` (`portSET_INTERRUPT_MASK_FROM_ISR()`) and a single clock gate. On ESP32-C5 that is about 10 ms. The lock is what damages the transaction:

- SPI, I2S, and Wi-Fi completion ISRs cannot run, so a transfer that needed service inside the window is aborted by the driver or by the peer.
- March A fills the live descriptor or payload with `0x00000000` / `0xFFFFFFFF` while the master is still fetching it.
- The restore writes `backup_chunk[]` over bytes the master stored after the backup. The transaction's data is discarded.
- Gating `PCR_GDMA_CLK_EN`, `PCR_SPI2_CLKM_EN`, and `PCR_I2S_TX_CLKM_EN` for the whole span freezes that transfer mid-beat. Restoring the enable bit does not rewind it to a clean boundary. The demo wrapper used to do this after a 250000-iteration wait even when `SPI_USR` was still set. That timeout-then-gate path is retired.

`bist_ram_test_march_a()` walks every partition before it returns. The IRQ key is taken in `bist_hd_audit_handle_diag()` before the call, so a nested `portSET_INTERRUPT_MASK_FROM_ISR()` / `portCLEAR_INTERRUPT_MASK_FROM_ISR()` in an application wrapper cannot drop the mask. Blocking every interrupt again does not protect the transfer.

### Proposed Solution
The caller in `bist_hd_audit_handle_diag()` already holds `bist_hd_platform_preempt_lock()` and `bist_hd_platform_irq_lock()` for the whole `bist_ram_test_march_a()` call. The march does not take or drop that lock per slice.

1. `heap_caps_walk(MALLOC_CAP_INTERNAL)`. Skip every block with `used == true`. Clamp a free block to `[_bist_hp_ram_start, _bist_hp_ram_end)` and to a 4-byte alignment. Wi-Fi RX/TX from `calloc_internal_wrapper()` is in-use for as long as the driver holds it, so those bytes are not written.
2. March each remaining free range in `CONFIG_ESP_BIST_HD_RAM_PARTITION_SIZE` slices (512 words, 2 KB) on the `.dram0.safe_ram` stack: copy the slice to `s_chunk_backup[]`, write `0`, read `0`, write `0xFFFFFFFF`, read it, copy the backup back. `esp_hw_stack_guard_monitor_stop()` runs before `sp` moves. The walk holds the heap lock, so this loop does not enable interrupts and does not resume the scheduler.
3. Do not write `MODEM_SYSCON_CLK_*`. `CLK_WIFIMAC_EN` stays as the driver left it.
4. After the walk returns, one gap: `portENABLE_INTERRUPTS()`, `xTaskResumeAll()`, set the running task's priority two steps down (`prio - 2`, 22 when the agent is 24), restore the previous priority, `vTaskSuspendAll()`, `portDISABLE_INTERRUPTS()`. The Wi-Fi task on this image is priority 23, so `xTaskResumeAll()` alone never switches to it.
5. Return with the caller's scheduler suspension and interrupt mask still held. `bist_hd_platform_irq_unlock()` arms the stack guard again on the task stack.

Free internal heap is tested on every audit. In-use blocks, including Wi-Fi DMA buffers and task stacks, are not tested again until they are freed. Before `esp_wifi_start()` most of the heap is free, so that earlier pass covers the bytes the driver later allocates. A stuck bit in a buffer the driver never frees is outside this runtime pass.

### Demo Stand-In
`__wrap_bist_ram_test_march_a()` in `main/app_controller.c` is the procedure above, linked with `--wrap=bist_ram_test_march_a`. `__real_bist_ram_test_march_a()` is not called. Backup, chunk index, result, and the 256-byte march stack are in `.dram0.safe_ram`. The ESP-BIST tree is unchanged.

---

## `IMP-5`: Kconfig Scoping for Class C Instruction Test & Enabling `bist_pc_test()` for LP Companion

### Problem
1. **Unnecessary Class C `.S` Compilation in IDF Builds**:
   - In `src/bist/Kconfig` (line 73), `CONFIG_ESP_BIST_CPU_INSTRUCTION_TEST` has:
     ```kconfig
     menuconfig ESP_BIST_CPU_INSTRUCTION_TEST
         bool "CPU Instruction Equivalence Test"
         default y if !ZEPHYR_ESP_BIST_MODULE && !NUTTX_ESP_BIST_MODULE
     ```
   - Because it is missing `&& !IDF_ESP_BIST_COMPONENT` (unlike `ESP_BIST_CPU_REG_TEST_RECIPROCAL` on line 35), all RV32IMAC instruction equivalence `.S` files (`bist_cpu_instructions_*.S`) are compiled into ESP-IDF ULP builds by default even though `bist_cpu_instructions_test()` is **only required for IEC 60730 Class C** and is never called by `bist_hd_companion.c`.
2. **Program Counter (`PC`) Test Disabled in IDF Builds**:
   - Conversely, `CONFIG_ESP_BIST_PROGRAM_COUNTER_TEST` (`bist_pc_test()`, which *is* required for **IEC 60730 Class B** Component 1.3 / `H.2.18.10.2`) is blocked by `depends on !IDF_ESP_BIST_COMPONENT` in `src/bist/Kconfig` (line 194), even though `src/soc/esp32c5/ld/idf.ld` already defines the `pc_region_1` and `pc_region_2` linker sections for it!

### Proposed Solution
1. Add `depends on !IDF_ESP_BIST_COMPONENT && !ZEPHYR_ESP_BIST_MODULE` to `ESP_BIST_CPU_INSTRUCTION_TEST` in `src/bist/Kconfig`.
2. Allow `CONFIG_ESP_BIST_PROGRAM_COUNTER_TEST` on the LP companion in `src/bist/Kconfig`, add `BIST_HD_BIT_PC` to `bist_hd_protocol.h`, and call `bist_pc_test()` in `run_postboot_tests()` and `run_runtime_tests()` in `bist_hd_companion.c`.

---

## `IMP-6`: Periodic Runtime Flash / IRAM CRC-32 Verification (`BIST_HD_AUDIT_FLASH` & LP Runtime Code CRC)

### Problem
1. **LP Companion Code in Volatile LP SRAM Only Checked at Post-Boot**:
   - On `ESP32-C5` / `ESP32-C6`, the LP companion's `.text` and `.rodata` (`~13.9 KB`) reside in volatile LP SRAM (`0x50000080`–`0x50003718`). `bist_flash_test()` verifies their CRC-32 against `.crc_section_text` and `.crc_section_data` in `run_postboot_tests()`, **but never in `run_runtime_tests()`**. Any runtime bit-flip in LP code after boot goes undetected.
2. **`BIST_HD_AUDIT_FLASH` Declared but Unimplemented on HP Host**:
   - Neither HP `.iram0.text` (`131 KB` executable code in volatile internal SRAM) nor HP `.flash.text` / `.flash.rodata` (XIP Flash) is verified at runtime.

### Proposed Solution
1. **LP Runtime Windowed Code CRC**: Add a non-blocking chunked CRC-32 step (`256 B` per companion loop) to `run_runtime_tests()` in `bist_hd_companion.c` so the entire `14 KB` LP `.text` + `.rodata` is re-verified every ~56 loops (`~1.4 s`) and reported in `BIST_HD_BIT_FLASH`.
2. **HP `BIST_HD_AUDIT_FLASH`**: Implement `BIST_HD_AUDIT_FLASH` in `bist_hd_audits.c` to compute a rolling CRC-32 over HP `.iram0.text` (`_iram_text_start`..`_iram_text_end`) and the ESP-IDF application image SHA-256 / CRC-32 descriptor (`esp_partition_get_sha256()`).

---

## `IMP-7`: Non-Destructive PMP / PMA Register Readback Audit in `BIST_HD_AUDIT_CSR`

### Problem
In `src/bist/core/cpu/bist_cpu_csr_regs.c`, `BIST_CPU_CSR_SKIP_MEM_PROTECT` skips all `pmpcfg0..3`, `pmpaddr0..15`, and `pmaaddr0..11` registers on ESP-IDF and Zephyr because the OS locks those entries at boot (`PMP_L = 1`), making destructive `0xAA`/`0x55` pattern tests impossible. However, skipping them leaves memory-protection CSR bit-flips undetected at runtime.

### Proposed Solution
In `bist_hd_audits.c` (`BIST_HD_AUDIT_CSR`):
1. During `bist_hd_agent_start()`, read all `pmpcfg0..3`, `pmpaddr0..15`, and `pmaaddr0..15` CSRs and store their golden 32-bit CRC (`s_golden_pmp_pma_crc`) in `.dram0.safe_ram`.
2. On every `BIST_HD_AUDIT_CSR` request, after running `bist_cpu_csr_regs_test()` on the trap CSRs, re-read all PMP and PMA CSRs, recompute their CRC-32, and return `BIST_HD_STATUS_FAIL` if the CRC deviates from `s_golden_pmp_pma_crc`.

---

## `IMP-8`: Implement `BIST_HD_AUDIT_CLOCK` (Reciprocal Cross-Core Clock Plausibility)

### Problem
On the LP core, both `bist_hd_comp_port_tick()` (`LP_TIMER`) and `lp_wdt` are clocked by `RTC_SLOW_CLK` (`~136 kHz` internal RC oscillator). If `RTC_SLOW_CLK` drifts slow, both the LP loop delay and the LP WDT timeout stretch together without detection (violating IEC 60730-1 Table H.1 Component 3 / `H.2.18.10.1`, which requires measuring clock frequency against an independent oscillator).

### Proposed Solution
Implement `BIST_HD_AUDIT_CLOCK` in `bist_hd_companion.c` and `bist_hd_audits.c`:
1. On `BIST_HD_AUDIT_CLOCK` `DIAG_REQ`, the HP agent returns its current `esp_timer_get_time()` timestamp (derived from the high-precision **48 MHz crystal oscillator `XTAL_CLK`** via `SYSTIMER`) in `rsp.payload`.
2. Across consecutive `BIST_HD_AUDIT_CLOCK` requests, the LP companion compares its own elapsed `LP_TIMER` delta (`\Delta t_{\text{LP}}` on `RTC_SLOW_CLK`) against the HP `SYSTIMER` delta (`\Delta t_{\text{HP}}` on `48 MHz XTAL_CLK`):
   \[
   \left| \frac{\Delta t_{\text{LP}} - \Delta t_{\text{HP}}}{\Delta t_{\text{HP}}} \right| \le \text{CONFIG\_ESP\_BIST\_CLOCK\_PERCENT\_FREQUENCY\_DRIFT}
   \]
3. If the relative drift exceeds the configured tolerance (e.g., `\pm 5\%` for RC slow clock or `\pm 1\%` for external 32.768 kHz crystal), the LP companion enters `bist_hd_safe_state()`.

---

## `IMP-9`: Implement `BIST_HD_AUDIT_STACK`, `BIST_HD_AUDIT_GPIO` & `BIST_HD_AUDIT_DUAL_CHANNEL`

### Problem
`BIST_HD_AUDIT_STACK`, `BIST_HD_AUDIT_GPIO`, and `BIST_HD_AUDIT_DUAL_CHANNEL` are declared in `bist_hd_protocol.h` (`lines 98–108`) and listed as `Declared` in `docs/internal/host_diagnostics.rst`, but are not yet wired into `bist_hd_companion.c` or `bist_hd_audits.c`.

### Proposed Solution
1. **`BIST_HD_AUDIT_STACK`**:
   - Provide `bist_hd_agent_register_task(TaskHandle_t task)` on the HP core (defaulting to the `bist_hd_agent` worker task and the task that called `bist_hd_agent_start()`).
   - When `BIST_HD_AUDIT_STACK` runs, verify that `uxTaskGetStackHighWaterMark(task) >= CONFIG_ESP_BIST_HD_MIN_STACK_HEADROOM_WORDS` and check the FreeRTOS `0xA5A5A5A5` stack-end canary words directly.
2. **`BIST_HD_AUDIT_GPIO` & `BIST_HD_AUDIT_DUAL_CHANNEL`**:
   - Allow configuring a safety output `LP_IO` / `RTC_GPIO` pin (`CONFIG_ESP_BIST_HD_SAFE_OUTPUT_GPIO`) directly in the LP companion so that:
     - During runtime, the LP companion can independently read the physical pad state via `GPIO_IN_REG`.
     - Inside `bist_hd_safe_state()`, the LP companion immediately drives the safety pin to its configured safe level (`LOW` or `HIGH`) in `< 10 us` before waiting for the `50 ms` LP WDT reset.

---

## `IMP-10`: HP SRAM Abraham Coupling-Fault Audit & Spurious IRQ Storm Rate Limiting

### Problem
1. **HP SRAM Only Runs `March-A`**:
   - On the LP companion, `run_runtime_tests()` executes both `bist_ram_test_march_a()` and `bist_ram_test_abraham()` (testing inter-partition coupling faults across pairs `(part_a, part_b)`). On the HP core, `BIST_HD_AUDIT_RAM` (`bist_hd_audits.c:99`) only calls `bist_ram_test_march_a()`.
2. **`BIST_HD_AUDIT_IRQ_LATENCY` Only Checks Lower-Bound Responsiveness, Not Spurious Upper-Bound Interrupt Storms**:
   - Currently, `BIST_HD_AUDIT_IRQ_LATENCY` verifies that the HP core answers a Q&A challenge within `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US`. However, IEC 60730-1 Table H.1 Component 2 (*Interrupt handling and execution*) requires detecting both **missing/delayed interrupts** and **excessive/spurious interrupt frequency** (interrupt storms).

### Proposed Solution
1. **HP Abraham Pair Step**: Add an option `CONFIG_ESP_BIST_HD_AUDIT_RAM_ABRAHAM` so `BIST_HD_AUDIT_RAM` advances one `(part_a, part_b)` pair of `bist_ram_test_abraham()` per audit cycle alongside `bist_ram_test_march_a()`.
2. **Interrupt Frequency Counter**: Track the total HP interrupt entry count (`s_hp_irq_count`) or CLIC interrupt counter per companion loop and verify that the delta stays within `[min_expected_irqs .. max_allowed_irqs]` per time slot.

---

## `IMP-11`: Bounded LP Companion Mailbox TX, `LP_WDT` Tamper Recovery & LP-Autonomous Handling of HP Software Resets (`rst:0xc / SW_CPU`)

### 11.1 Architectural & Safety Principle (Freedom From Interference)
In an asymmetric IEC 60730-1 / IEC 61508 safety architecture where the **LP Safety Companion (`ulp_lp_core`)** acts as the independent safety monitor and watchdog master for the **HP Host Processor**, **the monitored HP core must never reset, stall, or overwrite the running LP Safety Companion**.

Allowing or requiring the HP application to stop/reset the LP CPU (`LPPERI.clk_en.lp_cpu_ck_en = 0` / `ulp_lp_core_load_binary()`) on a warm HP reboot (`rst:0xc (SW_CPU)` from `esp_restart()`) violates **Freedom From Interference (FFI)**: a malfunctioning or runaway HP core could execute that exact code path to silence or corrupt its own safety monitor.

### 11.2 Root Cause of the `rst:0xc (SW_CPU)` Post-Reboot Failure in Current HDA
When the HP core executes `esp_restart()` (e.g., triggered by a remote IIoT reboot command `{"System":{"Reboot":true}}`), `esp_rom_software_reset_cpu(0)` resets **only** the HP CPU (`rst:0xc (SW_CPU)`), leaving the LP core and LP SRAM (`0x50000000`) running. Three interacting defects occur across ESP-IDF and `esp-bist`:

1. **ESP-IDF HP Reboot & Startup Silently Disarms `LP_WDT` (`WDT_RWDT`)**:
   - In `components/esp_system/port/soc/esp32c5/system_internal.c:152`, `esp_restart_noos()` overwrites `WDT_RWDT` (`LP_WDT`) with a `1000 ms` flashboot guard.
   - In `components/bootloader_support/src/bootloader_init.c:94`, the 2nd-stage bootloader reconfigures `WDT_RWDT` to `9000 ms`.
   - In `components/esp_system/startup_funcs.c:133` (`init_disable_rtc_wdt`), **ESP-IDF's HP startup code unconditionally disables `WDT_RWDT` (`LP_WDT`)** before `app_main()` is reached!
   - Consequently, when the LP Safety Companion stops feeding `LP_WDT` after entering `bist_hd_safe_state()`, **`LP_WDT` never fires** because the rebooting HP core disarmed it!

2. **Infinite Blocking (`MAILBOX_SEND_WAIT = -1`) in `bist_hd_comp_port_send()` Wedges the LP Companion**:
   - In `src/bist/companion/idf/bist_hd_comp_port_idf.c:19`:
     ```c
     #define MAILBOX_SEND_WAIT (-1)
     ```
     and in `src/bist/companion/zephyr/bist_hd_comp_port_zephyr.c:153`:
     ```c
     while (mbox_send_dt(&s_tx, &out) == -EBUSY) {
         bist_hd_comp_port_delay_us(HD_MBOX_RETRY_US);
     }
     ```
   - While the HP core is rebooting through the bootloader, the LP companion times out waiting for a Q&A challenge answer, enters `bist_hd_safe_state()`, and calls `bist_hd_comp_port_send(&notify)` (`BIST_HD_MSG_SAFE_STATE_NOTIFY`).
   - If an earlier `LP_STATUS` or `CHALLENGE` frame was unacknowledged when HP entered `esp_restart()` (or when `bist_hd_safe_state()` sends `SAFE_STATE_NOTIFY`), `lp_core_mailbox_send(s_mailbox, words[i], -1)` **spins in `while (1)` forever** waiting for an HP ACK!

3. **HP Attempting `ulp_lp_core_load_binary()` Over a Running LP Companion Corrupts Execution & Triggers a Delayed PMU Sleep-Reset**:
   - If the HP application naively calls `ulp_lp_core_load_binary()` + `ulp_lp_core_run()` on `rst:0xc (SW_CPU)`, `ulp_lp_core_stop()` sets `PMU.lp_ext.pwr1.sleep_req = 1` without gating `LPPERI.clk_en.lp_cpu_ck_en`.
   - Because `PMU.lp_ext.pwr0.slp_stall_en = 1` and `slp_reset_en = 1` remain armed from the prior boot with `slp_stall_wait = 255` (`LP_SLOW_CLK` cycles $\approx 1.7\text{ ms}$), the 240 MHz HP core finishes `hal_memset` + `hal_memcpy` + `ulp_lp_core_run()` in $< 200\text{ }\mu\text{s}$, and then **1.5 ms later the PMU sleep FSM finishes its countdown and stalls/resets the newly booted LP companion**.
   - As a result, `bist_hd_companion_init()` misses `AGENT_READY`, times out after `CONFIG_ESP_BIST_HD_AGENT_READY_TIMEOUT_US` (`2,500 ms` at `16 MHz`), sends `SAFE_STATE_NOTIFY` (which falsely unblocks HP's `AGENT_READY` mailbox send via `ETS_PMU_INTR_SOURCE`), and exits `main()` before `lp_wdt_init()` is ever called.

### 11.3 Proposed HDA (`esp-bist`) Solution

#### A. Bounded TX Timeout in `bist_hd_comp_port_send()` (`src/bist/companion/idf/bist_hd_comp_port_idf.c` & `zephyr`)
Replace `MAILBOX_SEND_WAIT (-1)` with a bounded cycle timeout (`CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US`, default `50 ms`) so the LP Safety Companion can **never** be deadlocked by an unresponsive or rebooting HP core:

```c
/* src/bist/companion/idf/bist_hd_comp_port_idf.c */
#ifndef CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US
#define CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US 50000
#endif

#define MAILBOX_SEND_TIMEOUT_US CONFIG_ESP_BIST_HD_CHALLENGE_WINDOW_US

int bist_hd_comp_port_send(const bist_hd_msg_t *msg)
{
    uint32_t words[BIST_HD_WIRE_WORDS_MAX];
    size_t nwords = 0;
    size_t i;
    int32_t timeout_cycles = us_to_cycles((int32_t)MAILBOX_SEND_TIMEOUT_US);

    if (bist_hd_msg_encode(msg, words, BIST_HD_WIRE_WORDS_MAX, &nwords) != 0) {
        return -1;
    }
    for (i = 0; i < nwords; i++) {
        if (lp_core_mailbox_send(s_mailbox, (lp_message_t)words[i], timeout_cycles) != ESP_OK) {
            return -1;
        }
    }
    return 0;
}
```

#### B. Active `LP_WDT` Enforcement in `bist_hd_safe_state()` & `bist_hd_companion_loop()` (`src/bist/companion/bist_hd_companion.c`)
Ensure that:
1. Even if `bist_hd_companion_init()` fails before `lp_wdt_init()` (e.g., `no AGENT_READY`), `bist_hd_safe_state()` **always arms `lp_wdt_init(CONFIG_ESP_BIST_WDT_TIMEOUT_US)`** so the system cannot sit in a watchdog-disabled state indefinitely.
2. While `s_in_safe_state == true` inside `bist_hd_companion_loop()`, if the chip has still not reset after `2 * CONFIG_ESP_BIST_WDT_TIMEOUT_US` (because HP's `esp_restart_noos()` / `bootloader_init` / `init_disable_rtc_wdt` reconfigured or disabled `LP_WDT` during a `SW_CPU` reboot), the LP companion **re-arms `lp_wdt_init(CONFIG_ESP_BIST_WDT_TIMEOUT_US)`** to deterministically escalate any HP-only `SW_CPU` reset into a clean, full hardware `WDT_STAGE_ACTION_RESET_SYSTEM` (`RTCWDT_SYS_RST`):

```c
/* src/bist/companion/bist_hd_companion.c */
static uint32_t s_safe_state_enter_tick;

void __attribute__((weak)) bist_hd_safe_state(void)
{
    bist_hd_msg_t notify = {0};

    if (s_in_safe_state) {
        return;
    }
    s_in_safe_state = true;
    s_safe_state_enter_tick = bist_hd_comp_port_tick();
    ESP_LOGE(TAG, "safe_state");

    /* Ensure LP_WDT is armed even if safe_state was entered during init
     * (before lp_wdt_init) or if HP reboot code tampered with RWDT. */
    lp_wdt_init(CONFIG_ESP_BIST_WDT_TIMEOUT_US);

    /* Best-effort notify (bounded timeout) so HP/pytest can observe companion judgment. */
    notify.type = BIST_HD_MSG_SAFE_STATE_NOTIFY;
    notify.payload = BIST_HD_STATUS_FAIL;
    (void)bist_hd_comp_port_send(&notify);
}

int bist_hd_companion_loop(void)
{
    uint32_t result;

    if (s_in_safe_state) {
        /* If LP_WDT has not reset the SoC within 2x WDT_TIMEOUT_US (e.g., because
         * an HP SW_CPU reboot overwrote or disabled WDT_RWDT in bootloader/startup),
         * re-arm LP_WDT so the LP companion deterministically forces a full system reset. */
        if (bist_hd_comp_port_elapsed_us(s_safe_state_enter_tick) >=
                (2u * (uint32_t)CONFIG_ESP_BIST_WDT_TIMEOUT_US)) {
            s_safe_state_enter_tick = bist_hd_comp_port_tick();
            lp_wdt_init(CONFIG_ESP_BIST_WDT_TIMEOUT_US);
        }
        return 0;
    }
    ...
```

#### C. Optional LP Companion Re-Handshake on `BIST_HD_MSG_AGENT_READY` (Without HP Touching LP Core)
Alternatively (or in addition to full `LP_WDT` escalation), if an HDA system wishes to allow the HP core to perform a warm `SW_CPU` restart (`esp_restart()`) while the LP companion remains continuously running:
1. **HP Side (`bist_hd_agent_start()` / App Startup)**:
   - On `esp_rom_get_reset_reason(0) == RESET_REASON_CPU0_SW` (`rst:0xc`), the HP core **must not** call `ulp_lp_core_load_binary()` or `ulp_lp_core_run()`. It simply calls `bist_hd_agent_start()` to send `BIST_HD_MSG_AGENT_READY`.
2. **LP Side (`bist_hd_companion.c`)**:
   - When configured with `CONFIG_ESP_BIST_HD_ALLOW_HOST_WARM_RESTART=y`, if the LP companion receives `BIST_HD_MSG_AGENT_READY` (or while waiting in `s_in_safe_state` during a bounded host-reboot window), the LP companion resets its protocol state (`s_seq = 0`, `s_checkpoint_armed = false`, `s_checkpoint_received = false`), re-runs `run_postboot_tests()`, sends `BIST_HD_BIT_POSTBOOT`, and resumes runtime Q&A and catalog audits—**entirely under LP companion control, without the HP core ever resetting or writing to LP SRAM**.

#### D. Hardware Access Permission Management (`LP_APM` / `LP_APM0` / `LP_TEE`) & ESP-IDF `Kconfig` Hardening
Today, ESP-IDF provides **no single `sdkconfig` option** that prevents the HP core from resetting the LP core or stops `esp_restart_noos()` from touching `LP_WDT` (`WDT_RWDT`):
- Setting `CONFIG_BOOTLOADER_WDT_ENABLE=n` (or `CONFIG_BOOTLOADER_WDT_DISABLE_IN_USER_CODE=y` in `components/bootloader/Kconfig.projbuild:281-311`) prevents `init_disable_rtc_wdt` (`startup_funcs.c:133`) from disabling `WDT_RWDT` right before `app_main()`, **but** `esp_restart_noos()` (`components/esp_system/port/soc/esp32c5/system_internal.c:149-160`) is unconditionally compiled under `#if SOC_RTC_WDT_SUPPORTED` to unlock `WDT_RWDT` and overwrite its timeout to `1000 ms` on every `esp_restart()`.
- `CONFIG_ULP_NORESET_UNDER_DEBUG` (`components/ulp/Kconfig:124`) only skips `lp_core_ll_reset_register()` when a JTAG debugger is attached (`esp_cpu_dbgr_is_attached()`).

However, **`ESP32-C5` and `ESP32-C6` provide two complementary hardware protection mechanisms—`LP_APM` / `LP_APM0` / `LP_TEE` (bus-matrix level) and locked RISC-V `PMP` entries (`PMP_L = 1`, CPU-core level)—that physically block unauthorized accesses to LP SRAM and LP peripherals**:

1. **What Happens in Hardware When a Protected Region Is Accessed**:
   - **Via `LP_APM0` / `LP_APM` / `LP_TEE` (`components/soc/esp32c5/include/soc/apm_defs.h:106-123`)**:
     - **Transaction Blocked Before Reaching Target**: A disallowed write (`sw`/`sh`/`sb`) is **dropped** at the APM filter—the target LP SRAM word or LP peripheral register (`LP_WDT`, `LPPERI`, etc.) is **never modified**. A disallowed read (`lw`) returns `0x00000000` instead of the register/memory contents.
     - **Hardware Exception Latched & Interrupt Asserted**: The APM controller latches the violation metadata (`excp_info.addr`, `excp_info.id` = `APM_MASTER_HPCORE` or DMA master ID, `excp_info.mode`, `excp_info.type` = `Authority exception` vs. `Space exception`, and `excp_info.regn`) in `LP_APM0_M0_EXCEPTION_INFO0/1_REG` / `LP_APM_M0/M1_EXCEPTION_INFO0/1_REG` and asserts `ETS_LP_APM0_INTR_SOURCE` / `ETS_LP_APM_M0_INTR_SOURCE` / `ETS_LP_APM_M1_INTR_SOURCE`.
     - **Optional Synchronous Bus Error Trap (`LP_TEE_BUS_ERR_RESP_EN`)**: When `apm_ll_lp_tee_enable_bus_err_resp(true)` is set on `LP_TEE`, a blocked peripheral access returns an AHB/APB bus error to the initiating CPU, trapping synchronously as a RISC-V **`Store/AMO access fault` (`mcause = 7`)** or **`Load access fault` (`mcause = 5`)** with `mtval` set to the faulting address.
     - *Hardware Privilege Note*: On `ESP32-C5` / `ESP32-C6`, `TEE_M0_MODE_CTRL_REG` (`APM_MASTER_HPCORE`) applies `REE0..2` restrictions when the HP CPU executes in `U-mode` (or for all non-CPU DMA masters unconditionally), whereas HP `M-mode` bus transactions default to `APM_SEC_MODE_TEE`.
   - **Via Locked HP RISC-V `PMP` Entries (`PMP_L = 1` in `pmpcfg`, Enforced Even in `M-mode`)**:
     - Unlike `TEE_M0_MODE_CTRL_REG`, a RISC-V Physical Memory Protection (`PMP`) entry with the **Lock bit (`PMP_L = BIT(7)`)** set is enforced by the HP CPU hardware **even when the HP CPU runs in Machine Mode (`M-mode`)**, and cannot be unlocked or modified by `M-mode` software until the HP CPU is reset.
     - If the HP CPU attempts to write to a `PMP_L | PMP_R` (read-only locked) region covering LP SRAM (`0x50000000..0x50003FFF` outside the mailbox struct) or `LP_WDT` / `LPPERI` (`0x600B1C00..0x600B2BFF`), the instruction is **aborted inside the HP CPU load/store unit before ever reaching the bus**, immediately raising a synchronous **`Store/AMO access fault` (`mcause = 7`)** into the ESP-IDF panic handler, while the LP Safety Companion and `LP_WDT` continue running undisturbed!
