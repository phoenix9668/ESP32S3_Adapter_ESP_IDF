# ESP32S3_Adapter_V2 Hardware Interface & RF Specification

> **Hardware Revision**: `ESP32S3_Adapter_V2` (Schematic `ESP32_Adapter_V2 V1.0`, 7 sheets, created `2026-01-30`, MCU sheet updated `2026-04-25`)
> **Wireless Configuration**: **E34-2G4H20D** 2.4 GHz FHSS wireless UART transceiver module; **4G module is NOT used** (onboard `H2` header unpopulated)

---

## 1. Hardware Architecture & Key Specifications

`ESP32S3_Adapter_V2` is an industrial multi-serial to 2.4 GHz wireless adapter board built around an **ESP32-S3-WROOM-1U-N16R8** MCU module. A **CH9434M** SPI-to-quad-UART bridge provides four independent serial channels, each equipped with dedicated **RS232 / RS485** transceivers selectable via paired DPDT slide switches. A 7-pin DIP header (`H1`) mounts an **E34-2G4H20D** 20 dBm 2.4 GHz frequency-hopping transceiver, while a wide-range `7 V–33 V DC` power stage supplies the board and two independently fused auxiliary power outputs.

| Subsystem | Key Device / Designator | Status | Core Hardware Specifications |
|---|---|---|---|
| **Main MCU** | `U1` `ESP32-S3-WROOM-1U-N16R8` | Active | Dual-core LX7 up to 240 MHz, 16 MB Flash, 8 MB OSPI PSRAM, IPEX antenna connector |
| **2.4 GHz RF** | `H1` `PM254V-11-07-H85` (**E34-2G4H20D**) | Active | Nordic nRF24L01+, 2.4–2.518 GHz, 20 dBm (100 mW), FHSS hopping, SMA-K connector |
| **Quad UART Bridge** | `U9` `CH9434M` (QFN-48 + `X1` 32 MHz) | Active | SPI to 4×UART, 1536 B FIFO/ch, active-low `INT#` interrupt & `RST` hardware reset |
| **Serial Transceivers** | `U3/U4` `SP3232EEY` · `U5–U8` `SP3485EN` | Active | 4× RS232 + 4× half-duplex RS485 (120 Ω term + 10 Ω series), `SW4–SW11` switching |
| **Power & Protection** | `U2` `LM2596S-5.0` · `Q3` `XC6220B331MR-G` | Active | 7–33 V input, 3× 1.5 A PTC + SS54A rev-prot, 5 V/3 A buck + 3.3 V/1 A LDO |
| **Reserved / Unused** | `CARD1` (`XKTF-015-N`) · `H2` (`FH-00882`) | Reserved / **Unused** | `CARD1`: reserved 1-bit MicroSD slot; `H2`: 4G header (**NOT used, keep unpopulated**) |

```mermaid
flowchart LR
    subgraph PWR["Power System (Sheet 2)"]
        CN1["CN1 Input 7V-33V"] --> F1["F1 PTC 1.5A + D4 SS54A"] --> U2["U2 LM2596S-5.0 (+5V/3A)"]
        CN1 --> F23["F2/D6 & F3/D7 Dual Prot"] --> CN23["CN2/CN3 VOUT1/VOUT2 Aux"]
        USBV["USB1 VBUS"] --> D8["D8 1N5819HW OR-ing"] --> U2
        U2 --> Q3["Q3 XC6220B331 (3.3V/1A LDO)"]
    end

    subgraph MCU["MCU & Onboard I/O (Sheet 1)"]
        ESP["U1 ESP32-S3-WROOM-1U-N16R8"]
        USB1["USB1 Type-C (IO19/20)"] <--> ESP
        SW1["SW1 4-Bit DIP (0x00-0x0F)"] --> ESP
        BTN["SW2 RESET / SW3 BOOT"] --> ESP
        ESP --> LEDS["LED1 Grn(IO17) / LED2 Blu(IO16)"]
    end

    subgraph RF["2.4 GHz Wireless (Sheet 6)"]
        E34["H1 E34-2G4H20D (20dBm FHSS · SMA-K · +5V)"]
    end

    subgraph SERIAL["Quad Industrial Serial (Sheets 3/4/5/7)"]
        CH["U9 CH9434M (32MHz X1)"] <--> XCVR["SP3232EEY(RS232) / SP3485EN(RS485)"] <--> SWS["SW4-SW11 (2x DPDT/ch)"] <--> TERM["CN4-CN7 3P + TPD2E007 ESD"]
    end

    ESP <-->|"UART1 (IO6/7) + M0/M1/AUX"| E34
    ESP <-->|"SPI2 (IO38-41) + INT#/RST"| CH
    ESP -->|"GPIO47/21/14/13 RS485 DE/RE#"| XCVR
```

## 2. Power Architecture & Protection (Schematic Sheet 2)

| Power Rail / Node | Connector / IC | Electrical Rating | Protection & Filtering | Notes |
|---|---|---|---|---|
| **Main DC Input** | `CN1` (`KF250-3.5-2P-1`) | `7 V – 33 V DC` (12 V / 24 V typ.) | 3 parallel `BSMD1812-150-33V` (1.5 A/33 V PTC) + `SS54A` (5 A/40 V) | Pin 1 Positive (`TP1`), Pin 2 `GND` |
| **Aux Power Out** | `CN2` (`VOUT1`) / `CN3` (`VOUT2`) | ~`VIN - 0.4 V`, `1.5 A` limit each | Independent `F2/D6` and `F3/D7` PTC + reverse-polarity diodes | Powers field devices; active only via `CN1` |
| **`+5V` Buck Rail** | `U2` `LM2596S-5.0(UMW)` | Fixed `5.0 V`, up to `3 A` | `C4/C7` 220 uF + `C5/C6` 10 uF, `L1` 33 uH, `D5` SS54A | `TP2`; Red `LED3` (`XL-1608SURC-06`) ON |
| **USB Power OR-ing** | `USB1` `VBUS` → `D8` | `5 V` via `1N5819HW-7-F` into `+5V` | `D1` (`LESD5D5.0CT1G`) ESD; blocks back-feed to host PC | USB-only: `+5V ≈ 4.5–4.7 V`, `CN2/CN3` off |
| **`VCC_3V3` Rail** | `Q3` `XC6220B331MR-G` | `3.3 V` LDO, up to `1 A` (SOT-25) | `C9` 10 uF in, `C8` 10 uF out; `R1`/`R39` (0 Ω) branch isolation | `TP3`; feeds MCU, CH9434M, and all transceivers |

---

## 3. Quad Industrial Serial Interfaces (CH9434M + RS232 / RS485, Sheets 3/4/5/7)

- **Quad UART Bridge `U9` (`CH9434M`)**: Connected via `SPI2` (`IO38`–`IO41`) with external `32 MHz` crystal `X1` (`C29`/`C31` 10 pF), active-low `INT#` (`IO42`), and active-low `RST` (`IO48`); `VCORE` (Pin 33) decoupled by `C30` (100 nF).
- **Physical Layer & Direction Control**: RS232 uses dual `SP3232EEY-L/TR` (`U3`/`U4`, 100 nF charge-pump caps). RS485 uses four half-duplex `SP3485EN-L/TR` (`U5`–`U8`) with tied `RE#`/`DE` pulled down by **10 kΩ** (`R20/25/30/35`, defaulting to Receive/Hi-Z at reset; High=TX, Low=RX), **10 Ω** series resistors on `A`/`B`, and fixed onboard **120 Ω termination** (`R17/22/27/32`).
- **Mode-Switch Rule**: Each channel uses **two 6-pin DPDT slide switches** (`MS-22C01-G010`, TTL side `SW4`–`SW7` + terminal side `SW8`–`SW11`). **Both switches of a channel must be set identically**: **Pin 1 / Pin 4 side = RS232**, **Pin 3 / Pin 6 side = RS485**.

| Channel | CH9434 Pins | RS232 IC | RS485 IC / DIR Pin | Paired Switches | 3P Terminal (`KF250-3.5-3P-1`) | Pin 1 / Pin 2 / Pin 3 | ESD Array (`TPD2E007`) |
|---|---|---|---|---|---|---|---|
| **CH0** | `TXD0`(17) / `RXD0`(20) | `U3` (Ch1) | `U5` / `GPIO47` | `SW4` + `SW8` | **`CN4`** | `RX0/A0` · `TX0/B0` · `GND` | `D9` (±12V / 485 rated) |
| **CH1** | `TXD1`(6) / `RXD1`(5) | `U3` (Ch2) | `U6` / `GPIO21` | `SW5` + `SW9` | **`CN5`** | `RX1/A1` · `TX1/B1` · `GND` | `D10` (±12V / 485 rated) |
| **CH2** | `TXD2`(4) / `RXD2`(38) | `U4` (Ch1) | `U7` / `GPIO14` | `SW6` + `SW10` | **`CN6`** | `RX2/A2` · `TX2/B2` · `GND` | `D11` (±12V / 485 rated) |
| **CH3** | `TXD3`(37) / `RXD3`(36) | `U4` (Ch2) | `U8` / `GPIO13` | `SW7` + `SW11` | **`CN7`** | `RX3/A3` · `TX3/B3` · `GND` | `D12` (±12V / 485 rated) |

> **Terminal Wiring**: RS232 mode: Pin 1=`RX` (to peer TX), Pin 2=`TX` (to peer RX), Pin 3=`GND`. RS485 mode: Pin 1=`A` (485+), Pin 2=`B` (485-), Pin 3=`GND`.

## 4. Onboard Control, Debug & Reserved Interfaces (Sheets 1 & 6)

| Interface | Designator & Part | Key Pins | Hardware Circuit & Electrical Characteristics |
|---|---|---|---|
| **USB Type-C** | `USB1` (`TYPEC-303-ACP16`) | `IO19` (`D-`), `IO20` (`D+`) | Direct to ESP32-S3 native USB Serial/JTAG (no external bridge); 5.1 kΩ `CC1/CC2` PD; `D1–D3` ESD |
| **4-Bit Address DIP** | `SW1` (`DSWB04LHGET`) | `IO9`/`IO3`/`IO8`/`IO18` (`ADDR1–4`) | 10 kΩ pull-ups (`R7–R10`) to `VCC_3V3`, common to `GND`; ON=Low, 16 hardware settings (`0x00–0x0F`) |
| **RESET / BOOT** | `SW2` / `SW3` (`TS-1088R-02526`) | `EN` (`CHIP_PU`) / `IO0` | `EN` RC delay (`R6` 10 kΩ + `C3` 1 uF); hold `BOOT` + tap `RESET` to enter ROM download mode |
| **Status LEDs** | `LED1` Grn / `LED2` Blu / `LED3` Red | `IO17` (`LED_G`) / `IO16` (`LED_B`) | `LED1/2` driven via 1 kΩ + `S8050` NPN (active-High, 10 kΩ series); `LED3` is `+5V` power indicator |
| **MicroSD (Reserved)** | `CARD1` (`XKTF-015-N`) | `IO10`(`DAT0`), `IO11`(`CLK`), `IO12`(`CMD`) | 1-bit SDMMC with 0 Ω series, 10 kΩ pull-ups, `D13–D15` (`LESD8D3.3CAT5G`) ESD; no CD pin |
| **4G Header (Unused)** | `H2` (`FH-00882`, 8P) | `IO1/IO2/IO43/IO44`, `+5V`, `GND` | **NOT used in this variant; leave `H2` unpopulated**; note `H2.5/H2.6` wire to `TXD0/RXD0` |

## 5. ESP32-S3 Key Hardware Pinout Summary (`U1` `ESP32-S3-WROOM-1U-N16R8`)

| Functional Group | ESP32-S3 GPIOs (Module Pin #) | Schematic Nets | Peripheral Connection & Electrical Notes |
|---|---|---|---|
| **E34 RF Header (`H1`)** | `IO4`(4), `IO5`(5), `IO6`(6), `IO7`(7), `IO15`(8) | `M0`, `M1`, `U1TXD`, `U1RXD`, `AUX` | `IO6` via `R4` (499 Ω) → E34 `RXD`; `IO7` ← `TXD`; `IO15` ← `AUX` |
| **CH9434 SPI2 & Ctrl** | `IO38`(31), `IO39`(32), `IO40`(33), `IO41`(34), `IO42`(35), `IO48`(25) | `SCS#`, `SCK`, `SDI`, `SDO`, `INT#`, `RST` | Direct to `U9` `CH9434M` (`SCS#`, `INT#`, `RST` active Low) |
| **RS485 Direction** | `IO47`(24), `IO21`(23), `IO14`(22), `IO13`(21) | `IO47`, `IO21`, `IO14`, `IO13` | Via 0 Ω + 10 kΩ PD to CH0(`U5`) / CH1(`U6`) / CH2(`U7`) / CH3(`U8`) `RE#/DE` |
| **Address DIP (`SW1`)** | `IO9`(17), `IO3`(15), `IO8`(12), `IO18`(11) | `ADDR1`, `ADDR2`, `ADDR3`, `ADDR4` | Weights 1 / 2 / 4 / 8; external 10 kΩ pull-ups, ON closes to GND |
| **USB / LED / Buttons** | `IO19`(13), `IO20`(14), `IO17`(10), `IO16`(9), `EN`(3), `IO0`(27) | `USB_DN/DP`, `LED_G/B`, `CHIP_PU`, `IO0` | Native Type-C USB, Green/Blue LEDs, RESET/BOOT buttons |
| **Reserved MicroSD** | `IO10`(18), `IO11`(19), `IO12`(20) | `SD_DATA`, `SD_CLK`, `SD_CMD` | Via 0 Ω + 10 kΩ pull-ups to `CARD1` (1-bit SDMMC) |
| **Unused 4G (`H2`)** | `IO1`(39), `IO2`(38), `IO43`(37), `IO44`(36) | `U2RXD`, `U2TXD`, `DTR`, `EN` | Routed to unpopulated `H2` (`IO2` via `R2` 499 Ω); keep open |
| **Restricted / Strapping** | `IO35`(28), `IO36`(29), `IO37`(30), `IO45`(26), `IO46`(16) | `NC` (Floating) | `IO35–37`: internal OSPI PSRAM; `IO45`/`IO46`: boot/VDD_SPI strapping — do NOT pull |

---

## 6. E34-2G4H20D 2.4 GHz Wireless Module RF Specifications

This board integrates the industrial-grade EBYTE **E34-2G4H20D** 2.4 GHz wireless transceiver module based on the Nordic `nRF24L01+` core with integrated PA/LNA and automatic FHSS frequency hopping for strong co-channel interference immunity in industrial 2.4 GHz environments.

| Category | Parameter | Specification | Conditions / Notes |
|---|---|---|---|
| **RF Architecture** | Core IC / Spread Spectrum | Nordic `nRF24L01+` · GFSK + **FHSS Auto Hopping** | High immunity against Wi-Fi / BLE co-channel interference |
| **Frequency Band** | Operating Frequency | **`2400 – 2518 MHz`** (2.4 GHz ISM license-free) | Default base frequency `2400 MHz` |
| **TX Performance** | Max Transmit Power | **`20 dBm` (~`100 mW`)** | Adjustable (`10 – 20 dBm`); 5.0 V supply recommended for full 20 dBm |
| **RX Performance** | Receiver Sensitivity | **`-102 dBm`** | Measured at `250 kbps` air data rate |
| **Data Rate** | Air Rate / UART Baud | Air **`250 kbps / 1 Mbps / 2 Mbps`**; UART `1200–115200 bps` | Factory default: `250 kbps` air rate, `9600 bps 8N1` UART |
| **Range** | Reference LOS Distance | **~`2.5 km`** | Clear open line-of-sight, 20 dBm, 250 kbps, 5 dBi antenna, 2.5 m height |
| **Antenna Interface** | Connector & Impedance | **`SMA-K`** (female jack, outer thread), **`50 Ω`** | Always attach a 50 Ω 2.4 GHz antenna before RF transmission |
| **Power & Current** | Supply Voltage | **`2.3 V – 5.5 V DC`** (Recommended: **`5.0 V`**) | Directly powered by the board's `+5V` rail via `H1.6` |
| **Power & Current** | TX / RX / Sleep Current | TX **`~110 mA`** (100–120 mA) · RX **`~21.5 mA`** · Sleep **`~75 µA`** | Typical values at 20 dBm full output power |
| **Mechanical** | Interface / Dimensions | TTL UART (3.3 V / 5 V compatible) · **`21 × 36 mm`** (excl. SMA) | 2.54 mm pitch 7-pin DIP module mounted on board socket `H1` |
| **Environment** | Operating / Storage Temp | **`-40 °C ~ +85 °C`** (Industrial) · Storage `-40 °C ~ +125 °C` | Humidity `10% – 90%` RH, non-condensing |

## 7. RF Header `H1` Pinout & Hardware Modes (Sheet 6)

### 7.1 `H1` (`PM254V-11-07-H85`) 7-Pin Header Definition

| `H1` Pin | Schematic Net | Test Point | ESP32-S3 Pin | E34-2G4H20D Pin | Electrical Function & Design Notes |
|---:|---|---|---|---|---|
| 1 | `M0` | `TP4` | `GPIO4` | `M0` (Input, weak PU) | Operating mode bit 0 (paired with `M1`; do not leave floating) |
| 2 | `M1` | `TP5` | `GPIO5` | `M1` (Input, weak PU) | Operating mode bit 1 (do not leave floating) |
| 3 | `U1TXD` | `TP6` | `GPIO6` (via `R4` 499 Ω) | `RXD` (TTL Input) | MCU TX → Module RX; `R4` provides current limiting / back-feed protection |
| 4 | `U1RXD` | `TP7` | `GPIO7` | `TXD` (TTL Output) | Module TX → MCU RX |
| 5 | `AUX` | `TP8` | `GPIO15` | `AUX` (Status Output) | Hardware busy/ready output: High = idle/ready, Low = busy/self-check/buffering |
| 6 | `+5V` | `TP2` | — | `VCC` | 5 V DC power supply (fed directly from onboard `+5V` rail) |
| 7 | `GND` | — | `GND` | `GND` | Power and signal ground |

### 7.2 `M0` / `M1` Hardware Operating Mode Truth Table

| Mode | `M1` (`GPIO5`) | `M0` (`GPIO4`) | Mode Name | Hardware Behavior |
|---|:---:|:---:|---|---|
| Mode 0 | `0` | `0` | Half-Duplex Transparent | UART and RF channel active for half-duplex transparent transfer |
| **Mode 1** | **`0`** | **`1`** | **Full-Duplex Transparent** | **UART and RF channel active for full-duplex transparent transfer (standard mode)** |
| Mode 2 | `1` | `0` | Reserved | Reserved (functions equivalently to Mode 0) |
| **Mode 3** | **`1`** | **`1`** | **Setting / Sleep Mode** | **RF disabled; fixed `9600 bps 8N1` UART for parameter setting & module reset** |

## 8. PCB Test Points & Hardware Engineering Notes

- **Key PCB Test Points (`TP1`–`TP22`)**:
  - **Power**: `TP1` (`CN1.1` 7–33 V input), `TP2` (`+5V` ~5.0 V), `TP3` (`VCC_3V3` 3.3 V ± 2%).
  - **RF (`H1`)**: `TP4` (`M0`), `TP5` (`M1`), `TP6` (`U1TXD`), `TP7` (`U1RXD`), `TP8` (`AUX`).
  - **CH9434M (`U9`)**: SPI/Ctrl `TP9` (`SCS#`), `TP10` (`SCK`), `TP12` (`SDI`), `TP14` (`SDO`), `TP16` (`INT#`), `TP22` (`RST`); 4× TTL UARTs `TP20/21` (`TXD0/RXD0`), `TP15/13` (`TXD1/RXD1`), `TP11/17` (`TXD2/RXD2`), `TP18/19` (`TXD3/RXD3`).
- **Hardware Design & Commissioning Notes**:
  1. **Switch in Matching Pairs**: For CH0–CH3, paired switches `SW4+SW8`, `SW5+SW9`, `SW6+SW10`, and `SW7+SW11` must slide to the same side (note: Sheet 5 of the schematic PDF visually overlaps `SW4–SW7` symbols; follow physical PCB silkscreen — 2× 6-pin DPDT switches per channel).
  2. **Fixed Onboard 120 Ω RS485 Termination**: All four channels (`U5–U8`) populate fixed 120 Ω resistors (`R17/R22/R27/R32`) across `A`–`B`. Suitable for point-to-point or bus endpoints; depopulate if connecting mid-bus on a multi-drop RS485 daisy chain.
  3. **Power & RF Transmission**: USB-only power delivers ~4.5–4.7 V on `+5V` through `D8` and does NOT power `CN2`/`CN3`. Supply `CN1` (7–33 V DC) for full 20 dBm RF operation or external loads, and always attach a 50 Ω 2.4 GHz SMA antenna before power-up.
  4. **Pin Isolation**: Keep 4G header `H2` unpopulated and unshorted; keep `IO35–IO37` (internal OSPI PSRAM) and `IO45`/`IO46` (strapping pins) floating.
