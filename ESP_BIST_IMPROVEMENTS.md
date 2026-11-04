# ESP-BIST Improvement Proposal: Hardware DMA Bus-Master Quiescing for Host Diagnostics Live RAM Audit (`BIST_HD_AUDIT_RAM`)

- **Target Component**: `espressif/esp-bist` (`>= 2.0.0-rc.1`)
- **Affected Subsystem**: Host Diagnostics (`src/bist/host/bist_hd_audits.c`, `src/bist/core/memory/bist_ram.c`, `src/bist/host/idf/bist_hd_platform_idf.c`)
- **Target SoCs**: `ESP32-C5`, `ESP32-C6`, `ESP32-P4`, `ESP32-H2`
- **Standard Reference**: IEC 60730-1 Annex H, Clause H.2.19.6 (*Variable Memory Check — March-A / Abraham*) & Freedom From Interference (FFI)

---

## 1. Executive Summary & Problem Statement

In `espressif/esp-bist`, the Host Diagnostics RAM Audit (`BIST_HD_AUDIT_RAM`) executes a destructive-with-restore **March-A** memory test (`bist_ram_test_march_a()`) over the live High-Performance (HP) internal SRAM span (`[_bist_hp_ram_start, _bist_hp_ram_end)`, which on ESP-IDF maps to `_heap_start` through `ORIGIN(sram_seg) + LENGTH(sram_seg)`).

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

While `bist_hd_platform_preempt_lock()` and `bist_hd_platform_irq_lock()` prevent **CPU-initiated** accesses to `_heap_start.._end` (by switching `sp` to `.dram0.safe_ram` and masking `mstatus.MIE`), **they do not stop non-CPU hardware DMA bus masters**.

On connected IIoT and HMI applications where Wi-Fi 6, Bluetooth LE (NimBLE), SPI LCD, or I2S Audio are active, hardware DMA controllers continuously read and write descriptor rings (`lldesc_t` / `gdma_link_list_item_t`) and RX/TX buffers allocated inside `_heap_start.._end` (`MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA`). This causes deterministic crashes or false-positive safety trips during `BIST_HD_AUDIT_RAM`.

---

## 2. Root Cause Analysis & Failure Modes

### 2.1 Why Hardware DMA Descriptors Must Reside in Internal SRAM (`_heap_start.._end`)
Even when external PSRAM (`CONFIG_SPIRAM=y`) is enabled and configured to absorb general heap allocations (`CONFIG_SPIRAM_USE_MALLOC=y`, `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y`, `CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL=y`), three classes of DMA structures **must** remain in internal SRAM (`_heap_start.._end`) due to silicon bus architecture constraints:

1. **Wi-Fi MAC & Baseband DMA (`libpp.a` / `libnet80211.a`)**:
   - The Wi-Fi MAC DMA engine only addresses internal SRAM (`0x40800000`–`0x4085FFFF`). All hardware RX/TX DMA descriptors and static RX/TX buffers (`CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM`, `CONFIG_ESP_WIFI_STATIC_TX_BUFFER_NUM`) are allocated from `_heap_start.._end` via `MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA`.
2. **BLE Link-Layer Controller Baseband DMA (`bt_osi_mem_malloc_internal`)**:
   - The BLE controller allocates its baseband exchange memory, advertising/ACL buffers, and link-layer descriptors strictly via `heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_DMA)`.
3. **General AHB GDMA Linked-List Descriptors (`gdma_link.c`)**:
   - On `ESP32-C5` and `ESP32-C6` (which do not have `SOC_NON_CACHEABLE_OFFSET_PSRAM`), `gdma_new_link_list()` requires all DMA descriptor nodes (`dmadesc_tx`, `dmadesc_rx` for SPI2 LCD, I2S0 Audio, UHCI, AES/SHA) to be allocated in internal SRAM (`MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA`).

### 2.2 Three Failure Modes Observed When DMA Runs Concurrent with `bist_ram_test_march_a()`

During `march_a_impl()`, each partition chunk (`BIST_ESP_RAM_BACKUP_CHUNK_SIZE` words) is saved to `backup_chunk[]` in `.dram0.safe_ram`, filled with `0x00000000`, verified and filled with `0xFFFFFFFF`, verified again, and finally restored from `backup_chunk[]`:

| Failure Mode | Hardware Mechanism | Observed Symptom |
| :--- | :--- | :--- |
| **FM-1: Corrupted DMA Descriptor Pointer Fetch** | While a chunk containing a live `lldesc_t` / `gdma_link_list_item_t` is temporarily filled with `0xFFFFFFFF` (Step 2 of March-A), an active GDMA, Wi-Fi MAC, or BLE baseband channel fetches the next descriptor address (`0xFFFFFFFF`). | Immediate bus error, peripheral state machine lockup, or unhandled hardware fault (system halt). |
| **FM-2: False-Positive March-A Readback Mismatch** | While a chunk containing an active Wi-Fi RX buffer or BLE ACL buffer is filled with `0x00000000` or `0xFFFFFFFF`, an incoming radio packet is written into that buffer by the MAC DMA engine before Step 2 or Step 3 readback completes. | `start_addr[offset + i]` no longer equals `0x00000000` or `0xFFFFFFFF`; `march_a_impl()` returns `BIST_ESP_RAM_TEST_ERR`, causing the LP Safety Companion to enter `bist_hd_safe_state()` and trigger an LP WDT reset. |
| **FM-3: Lost DMA Completion / Stale Buffer Restore** | A DMA engine updates a descriptor `owner` bit or writes payload bytes into a chunk after `backup_chunk[i] = start_addr[offset + i]` was already copied; at `restore_a:`, the CPU overwrites the new DMA data with the stale `backup_chunk[]` snapshot. | Corrupted network frames, dropped Wi-Fi/BLE connections, or stalled SPI/I2S DMA queues. |

---

## 3. Requirements for ESP-BIST Host Diagnostics DMA Quiescing

To satisfy **IEC 60730-1 Annex H (Clause H.2.19.6)** full-memory coverage on the HP core without sacrificing wireless or peripheral DMA stability, `espressif/esp-bist` should fulfill the following requirements:

### REQ-BIST-DMA-1: Atomic Hardware Bus-Master Clock Quiescing
- Before `bist_ram_test_march_a()` modifies any word in `[_bist_hp_ram_start, _bist_hp_ram_end)`, all non-CPU bus masters capable of accessing internal HP SRAM (Wi-Fi MAC/BB DMA, BLE MAC/BB DMA, 802.15.4 ZBMAC DMA, Modem Crypto/ETM DMA, and AHB/AXI GDMA) **shall** have their functional/bus clocks gated off.
- Clock gating **shall not** assert any peripheral or modem reset bits (`PCR_*_RST_EN` or `MODEM_SYSCON_MODEM_RST_CONF_REG`), ensuring all internal peripheral registers, FIFO pointers, and DMA descriptor state machines freeze in place and resume losslessly when clocks are restored.

### REQ-BIST-DMA-2: Pipeline & Bus-Matrix Drain Barrier
- Immediately after clearing the DMA clock-enable bits and before backing up the first SRAM chunk, the platform layer **shall** execute a full I/O and memory fence (`fence iorw, iorw`) followed by a short bus-drain delay (`>= 4` CPU cycles) to guarantee that any in-flight AHB/AXI burst beat already accepted by the bus matrix completes its SRAM write.

### REQ-BIST-DMA-3: `.dram0.safe_ram` Storage for Saved Clock State
- All variables holding the pre-audit clock-gate register snapshots **shall** be placed in the `.dram0.safe_ram` linker section (or on `ram_test_stack` inside `.dram0.safe_ram`).
- They **shall never** be stored on the caller's normal C stack or in standard `.bss`/`.data` if those regions overlap the marched span, because `march_a_impl()` overwrites the caller's stack with `0x00000000` and `0xFFFFFFFF` during the test.

### REQ-BIST-DMA-4: Per-Chunk (or Windowed) DMA & Interrupt Unmasking Option for Radio Coexistence
- On SoCs with large internal SRAM (`128 KB`–`768 KB`), marching the entire span in a single uninterrupted critical section masks interrupts and freezes radio clocks for `8 ms`–`25 ms`, which can exceed tight BLE connection intervals (`7.5 ms`) or `CONFIG_ESP_BIST_HD_IRQ_LATENCY_BUDGET_US`.
- `espressif/esp-bist` **should** support an optional windowed mode (`CONFIG_ESP_BIST_HD_RAM_CHUNKS_PER_LOCK`) where `march_a_impl()` gates DMA + masks IRQs for `K` partitions (e.g., `4 x 2 KB = 8 KB`, `< 0.6 ms` lock duration), restores DMA + unmasks IRQs briefly to allow pending radio/IRQ events to service, and continues until the span completes.

---

## 4. Validated Solution & Reference Implementation

### 4.1 Sequence Diagram (Validated on `ESP32-C5` Hardware)

```mermaid
sequenceDiagram
    participant Comp as LP Safety Companion
    participant HDA as HP Host Diagnostic Agent
    participant Plat as bist_hd_platform_dma_quiesce/resume
    participant HW as MODEM_SYSCON & PCR Registers
    participant March as bist_ram_test_march_a()

    Comp->>HDA: BIST_HD_MSG_DIAG_REQ (BIST_HD_AUDIT_RAM)
    HDA->>HDA: bist_hd_platform_preempt_lock()
    HDA->>HDA: irq_key = bist_hd_platform_irq_lock()
    HDA->>Plat: bist_hd_platform_dma_quiesce()
    Plat->>HW: Save PCR_GDMA/SPI2/I2S & MODEM_SYSCON_CLK_CONF* to .dram0.safe_ram
    Plat->>HW: Clear DMA clock-enable bits (no reset asserted)
    Plat->>HW: fence iorw, iorw + 4x nop bus drain
    HDA->>March: bist_ram_test_march_a() (_heap_start .. sram_seg_end)
    March-->>HDA: BIST_ESP_OK (all 2 KB chunks backed up, marched & restored)
    HDA->>Plat: bist_hd_platform_dma_resume()
    Plat->>HW: fence iorw, iorw + Restore PCR & MODEM_SYSCON clocks from .dram0.safe_ram
    HDA->>HDA: bist_hd_platform_irq_unlock(irq_key)
    HDA->>HDA: bist_hd_platform_preempt_unlock()
    HDA->>Comp: BIST_HD_MSG_DIAG_RSP (BIST_HD_STATUS_OK)
```

### 4.2 Proposed Upstream Changes in `espressif/esp-bist`

#### A. Platform Adapter Interface (`src/bist/host/include/bist_hd_platform.h`)
Add two platform hooks to `bist_hd_platform.h`:

```c
/**
 * @brief Quiesce all non-CPU hardware DMA bus masters (Wi-Fi/BLE MAC & BB DMA,
 *        AHB/AXI GDMA) before marching live HP SRAM.
 *        Must be called with CPU interrupts already masked.
 *        Saved register state must reside in .dram0.safe_ram.
 */
void bist_hd_platform_dma_quiesce(void);

/**
 * @brief Restore all hardware DMA bus-master clocks saved by
 *        bist_hd_platform_dma_quiesce().
 */
void bist_hd_platform_dma_resume(void);
```

#### B. Audit Dispatcher Hook (`src/bist/host/bist_hd_audits.c`)
Update the `BIST_HD_AUDIT_RAM` case in `bist_hd_audit_handle_diag()`:

```c
#ifdef CONFIG_ESP_BIST_HD_AUDIT_RAM
    case BIST_HD_AUDIT_RAM: {
        uint32_t irq_key;

        bist_hd_platform_preempt_lock();
        irq_key = bist_hd_platform_irq_lock();
        bist_hd_platform_dma_quiesce();
        status = status_from_bist(bist_ram_test_march_a());
        bist_hd_platform_dma_resume();
        bist_hd_platform_irq_unlock(irq_key);
        bist_hd_platform_preempt_unlock();
        break;
    }
#endif
```

#### C. ESP-IDF Platform Implementation (`src/bist/host/idf/bist_hd_platform_idf.c`)
For `ESP32-C5` / `ESP32-C6` (and analogous `PCR` / `LP_CLKRST` registers on `ESP32-P4`):

```c
#if defined(CONFIG_ESP_BIST_HD_AUDIT_RAM) && (defined(CONFIG_IDF_TARGET_ESP32C5) || defined(CONFIG_IDF_TARGET_ESP32C6))
#include "soc/soc.h"
#include "soc/pcr_reg.h"
#include "modem/reg_base.h"
#include "modem/modem_syscon_reg.h"

static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_conf1;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_modem_clk_fo;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_gdma_conf;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_spi2_clkm;
static volatile uint32_t __attribute__((section(".dram0.safe_ram"))) s_saved_pcr_i2s_tx_clkm;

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

#define BIST_MODEM_CLK_CONF1_GATE_MASK \
    (MODEM_SYSCON_CLK_BTMAC_EN         | \
     MODEM_SYSCON_CLK_BTBB_EN          | \
     MODEM_SYSCON_CLK_BT_APB_EN        | \
     MODEM_SYSCON_CLK_WIFI_APB_EN      | \
     MODEM_SYSCON_CLK_WIFIMAC_EN       | \
     0x1FFU)

IRAM_ATTR void bist_hd_platform_dma_quiesce(void)
{
    s_saved_pcr_gdma_conf   = REG_READ(PCR_GDMA_CONF_REG);
    s_saved_pcr_spi2_clkm   = REG_READ(PCR_SPI2_CLKM_CONF_REG);
    s_saved_pcr_i2s_tx_clkm = REG_READ(PCR_I2S_TX_CLKM_CONF_REG);
    s_saved_modem_clk_fo    = REG_READ(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG);
    s_saved_modem_clk_conf  = REG_READ(MODEM_SYSCON_CLK_CONF_REG);
    s_saved_modem_clk_conf1 = REG_READ(MODEM_SYSCON_CLK_CONF1_REG);

    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, 0U);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,
              s_saved_modem_clk_conf1 & ~BIST_MODEM_CLK_CONF1_GATE_MASK);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,
              s_saved_modem_clk_conf & ~BIST_MODEM_CLK_GATE_MASK);

    REG_WRITE(PCR_SPI2_CLKM_CONF_REG,   s_saved_pcr_spi2_clkm   & ~PCR_SPI2_CLKM_EN);
    REG_WRITE(PCR_I2S_TX_CLKM_CONF_REG, s_saved_pcr_i2s_tx_clkm & ~PCR_I2S_TX_CLKM_EN);
    REG_WRITE(PCR_GDMA_CONF_REG,        s_saved_pcr_gdma_conf   & ~PCR_GDMA_CLK_EN);

    __asm__ volatile("fence iorw, iorw\n"
                     "nop\n"
                     "nop\n"
                     "nop\n"
                     "nop\n" ::: "memory");
}

IRAM_ATTR void bist_hd_platform_dma_resume(void)
{
    __asm__ volatile("fence iorw, iorw" ::: "memory");

    REG_WRITE(PCR_GDMA_CONF_REG,        s_saved_pcr_gdma_conf);
    REG_WRITE(PCR_I2S_TX_CLKM_CONF_REG, s_saved_pcr_i2s_tx_clkm);
    REG_WRITE(PCR_SPI2_CLKM_CONF_REG,   s_saved_pcr_spi2_clkm);

    REG_WRITE(MODEM_SYSCON_CLK_CONF_REG,          s_saved_modem_clk_conf);
    REG_WRITE(MODEM_SYSCON_CLK_CONF1_REG,         s_saved_modem_clk_conf1);
    REG_WRITE(MODEM_SYSCON_CLK_CONF_FORCE_ON_REG, s_saved_modem_clk_fo);
}
#endif
```

---

## 5. Hardware Verification Summary on ESP-SensairShuttle (`ESP32-C5`)

- **Marched HP SRAM Span**: `0x4082F440` (`_heap_start`) to `0x4084E5A0` (`_bist_hp_ram_end`) = **`127,328` bytes (`100%` of HP dynamic internal SRAM)**.
- **Safe-RAM Region**: `0x4082D9C0` (`_safe_ram_start`) to `0x4082EAE8` (`_safe_ram_end`), holding the `4,096`-byte `backup_chunk`, `256`-byte `ram_test_stack`, and `24`-byte saved DMA clock-gate registers.
- **Concurrent Active Peripherals Verified**:
  1. **Wi-Fi 6 (`802.11ax`) Station** + **ESP RainMaker mTLS MQTT** (`BIST Diagnostics: "LP:40000067h OK | HP:OK | IO4:OK"` reported continuously every 30 s).
  2. **Bluetooth 5 LE (NimBLE)** Assisted Claiming & Provisioning.
  3. **SPI2 GDMA (`ST7789P3` 240x284 LCD)** + **I2S0 PDM TX GDMA (`NS4150B` Speaker)** + **I2C0 (`BME690` + `CST816S` Touch)**.
  4. **Execution Duration**: `~9–10 ms` per full-memory HP March-A audit (`HP:RAM 10m` badge on the LCD), with zero false-positive faults and zero dropped network connections.
