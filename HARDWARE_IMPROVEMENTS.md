# Hardware Design Improvements for IEC 60730-1 / IEC 61508 Functional Safety (`HARDWARE_IMPROVEMENTS.md`)

- **Target Board**: `SCH-ESP-SensairShuttle-MainBoard-V1_0` (`ESP32-C5-WROOM-1-N16R8`)
- **Recipient**: Hardware / PCB Engineering Team
- **Reference Standard**: IEC 60730-1 Edition 5.1 (2022-02) Annex H, Table H.1 (*Class B Control Functions*) & IEC 61508-2

---

## Executive Summary

During the development and hardware verification of the **IEC 60730-1 (Class B) CO2 Safety & Fail-Safe Relay Controller** on the **ESP-SensairShuttle v1.0** mainboard, several board-level schematic limitations were identified that required software workarounds or restricted hardware diagnostic coverage.

This document specifies **8 actionable PCB / schematic improvements (`HW-IMP-1` through `HW-IMP-8`)** for the next hardware revision (`V1.1` / industrial safety carrier board) so the platform can achieve clean, zero-compromise IEC 60730-1 Class B / SIL-2 hardware certification.

---

## 1. Power Supply, Reference & Battery Monitoring Improvements

### `HW-IMP-1` (CRITICAL): Dedicated Precision Supply Voltage Divider & External Window Supervisor (Do Not Share `GPIO6` / `OPA_OUT` With the Analog Microphone)
- **Current V1.0 Schematic Limitation (`SCH Page 2, MIC Section`)**:
  - `GPIO6` (`ADC1_CH5`) is wired to **`OPA_OUT`**, the output of the `U2` (`LMV321IDBVR`) microphone pre-amplifier AC-coupled through `C7` (`4.7 uF`) and DC-biased from `AUDIO_3V3` by `R5` (`56 kOhm`) and `R9` (`8.2 kOhm`) at \(\approx 421\,\text{mV}\).
  - Using `GPIO6` (`OPA_OUT`) as a `3.3 V` supply plausibility monitor has three major drawbacks:
    1. **Acoustic AC Modulation**: Loud ambient noise or the on-board `NS4150B` alarm buzzer superimposes an AC audio waveform from `U2` (`LMV321`, gain \(\approx 68\times\)) onto the `421 mV` DC bias at `GPIO6`, which can cause false supply-rail plausibility trips during an active audible alarm!
    2. **Gated Power Domain (`AUDIO_3V3` vs. `VCC_3V3`)**: `R5` is tied to `AUDIO_3V3` (switched through P-MOSFET `Q2` by `GPIO5` / `PWR_CTRL`), not directly to the primary `VCC_3V3` buck rail (`U4 TLV62569DBVR`) or `VDD_SENSOR`.
    3. **Low ADC Dynamic Range Utilization**: A `421 mV` nominal pin voltage uses less than `13%` of the `ADC1` `12 dB` full-scale range (`0..3300 mV`), magnifying ADC quantization and eFuse calibration error by \(7.83\times\) (\(\frac{56 + 8.2}{8.2}\)).
- **Recommended V1.1 Schematic Change**:
  1. **Dedicated Precision Divider on an Unused ADC1 Channel**: Route a dedicated `0.1%` precision resistor divider (`100 kOhm / 100 kOhm` + `100 nF` C0G filter capacitor) from `VCC_3V3` (or `VIN` / `5V`) to a dedicated `ADC1` pin (`1650 mV` nominal = `50%` of ADC full scale) completely isolated from the `LMV321` microphone circuit.
  2. **External Hardware Window Voltage Supervisor (IEC 60730-1 Table H.1 Component 8 / H.27.1.2)**: Replace the simple `R13` (`10 kOhm`) + `C11` (`1 uF`) RC network on `ESP_EN` with a precision hardware window voltage supervisor IC (e.g., `TPS3850` or `TLV803E` with `3.00 V` undervoltage and `3.60 V` overvoltage thresholds) that asserts `ESP_EN = LOW` and directly disables the external relay driver if `VCC_3V3` drifts outside `[3.00 V .. 3.60 V]`.

---

### `HW-IMP-2` (HIGH): Add `VBAT_IN` Voltage Divider and Route `TP4057` `CHRG#` Status Pin (`SCH Page 3, Bat Charge`)
- **Current V1.0 Schematic Limitation**:
  - `U7` (`TP4057` 500 mA Li-Ion charger) charges the battery on `CN8` (`VBAT_IN`), and `Q1` (`AO3401A`) automatically switches the board between `VBUS` (`5V` USB-C) and `VBAT_IN`.
  - However, neither `VBAT_IN` nor `U7 Pin 1 (CHRG#)` is connected to any `ESP32-C5` GPIO/ADC pin (`CHRG#` only drives `LED1`). Consequently, the firmware has **zero visibility** into battery voltage, State-of-Charge (SoC %), battery presence, or whether the unit is running on backup battery power during a mains outage.
- **Recommended V1.1 Schematic Change**:
  1. Add a high-impedance switched/low-leakage voltage divider (`220 kOhm / 220 kOhm` + `100 nF`) from `VBAT_IN` (`CN8 Pin 1`) to an `ESP32-C5` ADC1 channel so firmware can monitor `VBAT` (`3.0 V .. 4.2 V` \(\rightarrow\) `1.50 V .. 2.10 V`).
  2. Route `U7 Pin 1 (CHRG#)` via a `10 kOhm` series isolation resistor to an `ESP32-C5` digital input (or I2C GPIO expander) to detect charging state and mains/USB power loss.

---

## 2. Fail-Safe Actuator & External Header (`CN4`) Improvements

### `HW-IMP-3` (CRITICAL): Dual-Channel Hardware AND-Gated Relay Driver (`HP_GPIO` \(\land\) `LP_IO`)
- **Current V1.0 Schematic Limitation (`SCH Page 3, External GPIO CN4`)**:
  - Connector `CN4` exposes raw MCU pins directly (`Pin 1 = EXT_IO2 / GPIO5`, `Pin 2 = EXT_IO1 / GPIO4`, `Pin 3 = VCC_3V3`, `Pin 4 = GND`).
  - Furthermore, the single actuator output (`GPIO4`) is driven solely by the HP core; if the HP core hangs, the relay remains energized until the LP Safety Companion's checkpoint deadline expires and the `50 ms` LP WDT resets the entire SoC.
- **Recommended V1.1 Schematic Change**:
  - Implement a **Dual-Channel Hardware AND Gate** (`74LVC1G08` or dual series NPN/N-MOSFETs) driving the relay coil:
    - **Input A (`HP_RELAY_CMD`)**: Driven by the HP core (`GPIO4`) based on CO2 concentration.
    - **Input B (`LP_SAFETY_EN`)**: Driven directly by an **LP-Core RTC GPIO (`LP_IO`)** controlled exclusively by the bare-metal LP Safety Companion (`bist_hd_companion`).
  - **Benefit**: The LP Safety Companion can de-energize the safety relay in **`< 10 us`** upon detecting any LP or HP BIST failure, before the SoC even resets, and neither processor core can energize the relay alone (true 1oo2 hardware safety cut-off architecture).

```mermaid
flowchart LR
    HP["HP Core (GPIO4)<br/>Process Control"] --> AND["Hardware AND Gate<br/>(74LVC1G08 / Dual Series FET)"]
    LP["LP Safety Companion (LP_IO)<br/>Independent Safety Enable"] --> AND
    SUP["3.3V Window Supervisor<br/>(PG / RESET#)"] --> AND
    AND --> COIL["Forcibly Guided Safety Relay<br/>(EN 61810-3 Coil)"]
    COIL -.->|"Mechanically Linked<br/>NC Mirror Contact"| FB["Feedback Input GPIO<br/>(Welded-Contact Check)"]
```

---

### `HW-IMP-4` (HIGH): Free `CN4 Pin 1` (`EXT_IO2`) from `GPIO5` (`PWR_CTRL` / `BSP_LCD_EN`) and Fix `CN4` Pin Ordering
- **Current V1.0 Schematic Limitation (`SCH Page 2 & Page 3`)**:
  - On the 4-pin External GPIO header `CN4`, **Pin 1 (`EXT_IO2`) is shared with `GPIO5` (`PWR_CTRL`)**, which switches the `Q2` (`AO3401A`) P-MOSFET supplying `LCD_3V3` and `AUDIO_3V3`!
  - As a result:
    1. Only **1 usable GPIO (`GPIO4` on Pin 2)** is actually available on the 4-pin external header when the LCD or audio amplifier is used.
    2. We cannot wire the **Normally-Closed (`NC`) auxiliary mirror contact** of an IEC 61810-3 forcibly guided relay back into `CN4 Pin 1` (`EXT_IO2`) without shutting off the LCD power rail!
    3. On `CN4`, **`Pin 2` (`GPIO4`) is physically adjacent to `Pin 3` (`VCC_3V3`)**. A single stray wire strand or solder bridge on the external connector shorts `GPIO4` directly to **`3.3V` (`HIGH` = Energize Relay = Unsafe State)**!
- **Recommended V1.1 Schematic Change**:
  1. Move `PWR_CTRL` (`Q2` gate) off `EXT_IO2` (`GPIO5`) so `CN4` provides **two independent external GPIOs**: one for the **Relay Coil Output** and one for the **Forcibly Guided Relay `NC` Mirror Contact Input** (`CONFIG_CO2_RELAY_FEEDBACK_GPIO`).
  2. Re-order `CN4` pins to place **`GND` between the Relay Drive pin and `VCC_3V3`** (e.g., `Pin 1: RELAY_OUT`, `Pin 2: GND`, `Pin 3: RELAY_FB_IN`, `Pin 4: VCC_3V3`) so an adjacent pin-to-pin short on `CN4` defaults to `GND` (the fail-safe de-energized state) rather than `VCC_3V3`.

---

## 3. Communication Bus & Pin-Mux Isolation Improvements

### `HW-IMP-5` (CRITICAL): Separate Safety Sensor I2C Bus (`ShuttleBoard`) from QM Capacitive Touch I2C Bus (`CST816S`)
- **Current V1.0 Schematic Limitation (`SCH Page 2 & Page 3`)**:
  - `GPIO2` (`SDA`) and `GPIO3` (`SCL`) are shared between:
    - The **Safety-Critical Sensor** (`ShuttleBoard-BME690` at `0x76` on `CN3`),
    - The **QM Capacitive Touch Controller** (`CST816S` at `0x15` on `X1` LCD FPC), and
    - The external I2C Grove/JST connector (`CN5`).
- **Why This Violates IEC 60730-1 Freedom From Interference (FFI)**:
  - During this project, concurrent polling of `CST816S` (`0x15`) by the `LVGL` task and `BME690` (`0x76`) by `main_task` across `BIST_HD_AUDIT_RAM` interrupt-lock windows caused `I2C0` bus contention and hardware FSM resets.
  - Worse, the LCD FPC cable (`X1`) is exposed to user finger ESD. If an ESD strike causes the `CST816S` touch IC to latch `SDA` (`GPIO2`) low, it takes down the `BME690` safety sensor bus simultaneously, and `LCD_TP_RST` is not routed to a dedicated MCU GPIO (`BSP_LCD_RST = GPIO_NUM_NC`).
- **Recommended V1.1 Schematic Change**:
  1. Route the **LCD Touch Controller (`LCD_TP_SCL` / `LCD_TP_SDA`)** to a separate pin pair (or bit-banged/LP_I2C bus) isolated from the `BM_SCK/SCL` + `BM_SDI/SDA` ShuttleBoard safety sensor bus.
  2. Route the `CST816S` **`TP_RST`** and **`TP_INT`** pins (`X1` pins) to dedicated GPIOs so the touch controller can be hardware-reset independently and use interrupt-driven touch events (`LV_INDEV_MODE_EVENT`) instead of continuous 30 ms I2C polling.

---

### `HW-IMP-6` (MEDIUM): Eliminate Pin-Mux Collisions Between ShuttleBoard (`BM_SDO`, `BM_G1`, `BM_G2`) and On-Board Peripherals (`GPIO0`, `GPIO8`, `GPIO9`, `GPIO28`)
- **Current V1.0 Schematic Limitation (`SCH Page 2`)**:
  - Several nets are double-mapped between the ShuttleBoard socket (`CN3`) and on-board peripherals:
    - **`GPIO28`** is wired to **both** the `ESP_BOOT` tactile button (`SW1`) **and** ShuttleBoard pin `BM_G1` (which is why pressing the Boot button or a sensor interrupt on `BM_G1` collides).
    - **`GPIO9`** is wired to `BM_SDO` (which selects the `BME690` I2C address `0x76` vs `0x77`), while the `espressif/esp_sensairshuttle` BSP header erroneously defines `BSP_BUTTON_BOOT_IO = GPIO_NUM_9`.
    - **`GPIO8`** is used by `bsp_audio.c` as the inverted I2S PDM speaker output (`SPEAKER_N_IO = GPIO_NUM_8`), while the schematic labels `GPIO0` as `PDM_N` and `BM_G2`.
- **Recommended V1.1 Schematic Change**:
  1. Dedicate `GPIO28` exclusively to `ESP_BOOT` (`SW1`) and do not tie `BM_G1` to the boot strapping pin.
  2. Fix the `PDM_N` net mismatch between `GPIO0` and `GPIO8` on the schematic vs. `espressif/esp_sensairshuttle` BSP (`src/bsp_audio.c`), and provide a hardware jumper or dedicated pull-down resistor on `BM_SDO` so the ShuttleBoard I2C address (`0x76`) cannot be disturbed by GPIO re-configuration.

---

## 4. Clock & Audible Alarm Hardware Improvements

### `HW-IMP-7` (MEDIUM): Populate External `32.768 kHz` Quartz Crystal on `LP_XTAL` for Independent Clock Plausibility (IEC 60730-1 Table H.1 Component 3)
- **Current V1.0 Schematic Limitation**:
  - The `ESP32-C5` relies on the internal `136 kHz` `RC_SLOW_CLK` oscillator for the LP core and RTC timer when no external `32.768 kHz` crystal is populated.
  - Because `RC_SLOW_CLK` has a temperature/voltage drift of \(\pm 5\%\), the reciprocal clock cross-check between the `48 MHz` main crystal (`XTAL_CLK`) and the LP clock must use a wide tolerance window.
- **Recommended V1.1 Schematic Change**:
  - Populate a `32.768 kHz` (\(\pm 20\,\text{ppm}\)) SMD crystal + load capacitors on the `ESP32-C5` `XTAL_32K_P` / `XTAL_32K_N` pins (`CONFIG_RTC_CLK_SRC_EXT_CRYS=y`). This gives the LP Safety Companion an independent quartz timebase to audit the `48 MHz` HP crystal within `< 0.1%` accuracy per IEC 60730-1 Clause H.2.18.10.1.

---

### `HW-IMP-8` (LOW): Add `NS4150B` Audio Amplifier Pull-Down & Current-Sense / Fault Feedback (`SCH Page 2, PA Section`)
- **Current V1.0 Schematic Limitation**:
  - `PA_CTL` (`GPIO1`) drives `Pin 1 (CTRL)` of `U3` (`NS4150B` Class-D Amplifier) without an external pull-down resistor on the PCB (relying on internal pad pull-down during reset), and there is no feedback from the speaker output (`J3`) to verify that the speaker coil is connected and not open-circuit.
- **Recommended V1.1 Schematic Change**:
  - Add a `100 kOhm` external pull-down resistor on `PA_CTL` (`GPIO1`) to prevent speaker pop during power-up/reset, and if the audible alarm is claimed as a primary safety warning indicator, add a low-side sense resistor or piezo feedback path to detect an open-circuit speaker on `J3`.

---

## 5. Summary Table for PCB Revision `V1.1`

| ID | Priority | Schematic Sheet / Area | Current V1.0 Issue | Recommended V1.1 Hardware Fix |
| :--- | :---: | :--- | :--- | :--- |
| **`HW-IMP-1`** | **CRITICAL** | Page 2 (`MIC` / `GPIO6`) & Page 3 (`3V3`) | `GPIO6` (`ADC1_CH5`) is shared with the `LMV321` mic output (`OPA_OUT`), biased at only `421 mV` (`56k/8.2k`) from switched `AUDIO_3V3` and modulated by audio. | Add a dedicated `100k/100k` precision divider directly on `VCC_3V3` (`1.65 V` midpoint) + external window voltage supervisor IC on `ESP_EN`. |
| **`HW-IMP-2`** | **HIGH** | Page 3 (`Bat Charge` / `U7 TP4057`) | `VBAT_IN` (`CN8`) has no ADC divider and `TP4057` `CHRG#` only drives `LED1` (`BSP_CAPS_BAT = 0`). | Add switched `220k/220k` `VBAT_IN` ADC divider and route `TP4057` `CHRG#` to an MCU GPIO. |
| **`HW-IMP-3`** | **CRITICAL** | Page 3 (`External GPIO CN4`) | Single-channel `GPIO4` relay drive; LP Safety Companion cannot cut off the relay without a full SoC WDT reset. | Add an on-board 2-input hardware AND gate (`HP_GPIO4` \(\land\) `LP_IO`) + flyback diode for 1oo2 dual-core relay cut-off. |
| **`HW-IMP-4`** | **HIGH** | Page 3 (`CN4` Pinout & `GPIO5`) | `CN4 Pin 1` (`EXT_IO2`) is shared with `GPIO5` (`PWR_CTRL` for LCD/Audio), and `Pin 2` (`GPIO4`) is adjacent to `Pin 3` (`VCC_3V3`). | Free `EXT_IO2` for forcibly guided relay `NC` mirror contact feedback, and place `GND` between `RELAY_OUT` and `VCC_3V3`. |
| **`HW-IMP-5`** | **CRITICAL** | Page 2 & Page 3 (`I2C` `GPIO2`/`GPIO3`) | Safety sensor (`BME690` `0x76`) and QM LCD touch (`CST816S` `0x15`) share `I2C_NUM_0`, and `TP_RST`/`TP_INT` are not connected. | Isolate `LCD_TP_SDA/SCL` onto a separate bus from `BM_SDA/SCL`, and route `TP_RST` + `TP_INT` to MCU GPIOs. |
| **`HW-IMP-6`** | **MEDIUM** | Page 2 (`MCU` / `Shuttle Board`) | `GPIO28` shared between `ESP_BOOT` and `BM_G1`; `PDM_N` schematic (`GPIO0`) vs. BSP (`GPIO8`) mismatch. | Isolate `ESP_BOOT` (`GPIO28`) from `BM_G1` and align `PDM_N` pinout with the BSP. |
| **`HW-IMP-7`** | **MEDIUM** | Page 2 (`MCU` Clock) | No external `32.768 kHz` crystal on `LP_XTAL` (uses internal `RC_SLOW_CLK`). | Populate `32.768 kHz` crystal on `XTAL_32K_P/N` for `< 0.1%` IEC 60730-1 clock cross-check. |
| **`HW-IMP-8`** | **LOW** | Page 2 (`PA` / `NS4150B`) | No external pull-down on `PA_CTL` (`GPIO1`) and no open-speaker detection on `J3`. | Add `100 kOhm` pull-down on `PA_CTL` (`GPIO1`) and optional speaker current sense. |
