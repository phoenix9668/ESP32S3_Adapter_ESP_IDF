# BW-JZSW-200 Data Communication Gateway (V2) — Technical Specification

> **Manufacturer**: Beijing Goke Agriculture Machinery Co.,Ltd. (GOKE 国科农牧)  
> **Model Number**: `BW-JZSW-200` (V2)  
> **Wireless Configuration**: **2.4 GHz FHSS Wireless Transceiver**; reserved `Wi-Fi` expansion port factory dust-sealed  
> **Firmware Version**: `V2.0` · **Document Revision**: `Rev 1.0`

---

## 1. Product Overview & Key Highlights

The **BW-JZSW-200 (V2)** is a commercial-grade **2.4 GHz wireless serial data communication gateway** purpose-built for smart agriculture and commercial telemetry deployments. Housed in a sandblasted anodized aluminum wall-mount enclosure, the unit integrates a next-generation high-performance dual-core MCU, a high-power 2.4 GHz frequency-hopping (FHSS) wireless module, a dedicated quad commercial serial controller, and a wide-input protected power management architecture to deliver dependable weighing-instrument telemetry and bidirectional serial command routing.

### Product Appearance

| Front 3/4 View (`WEIGHT` / `POWER` Aviation Ports) | Top Panel Silkscreen |
| :---: | :---: |
| ![BW-JZSW-200 Front View](./images/bw-jzsw-200-front.jpg) | ![BW-JZSW-200 Top View](./images/bw-jzsw-200-top.jpg) |

| Right Side (`RX` / `TX` LEDs & `SWITCH`) | Rear Edge (`RF` SMA-K & Sealed `Wi-Fi`) |
| :---: | :---: |
| ![BW-JZSW-200 Right Side](./images/bw-jzsw-200-side.jpg) | ![BW-JZSW-200 Rear RF Port](./images/bw-jzsw-200-rf.jpg) |

### Key Product Highlights

- **Interference-Resistant 2.4 GHz FHSS Wireless**: Commercial-grade 2.4 GHz RF transceiver with PA/LNA front-end, up to `20 dBm` (`100 mW`) TX power, `-102 dBm` receive sensitivity, automatic FHSS hopping, full-duplex transparent transmission, and `~2.5 km` reference line-of-sight range.
- **Multi-Channel RS232 / RS485 Commercial Serial Hub**: Dedicated 4-channel serial controller (`1536 B` hardware buffer per channel) supporting hardware-selectable RS232 / half-duplex RS485, automatic RS485 direction control, onboard `120 Ω` bus termination, and port-level ESD surge protection.
- **Wide-Voltage Power Management & Multi-Stage Protection**: Nominal **`DC 12–24 V`** aviation input (internal wide-voltage power management tolerates `7–33 V DC`), featuring multi-branch resettable over-current protection (PTC), reverse-polarity protection, high-efficiency DC-DC regulation, and low-noise LDO stabilization.
- **Multi-Brand Weighing Scale Compatibility & Bi-Dir Control**: Dedicated weighing channel natively handles mainstream scale protocols (standard CR/LF terminators, JJ series, and EZ series weighing indicators); bidirectional peripheral channel supports downlink commands and automatic idle-framed responses.
- **CRC32 Data Integrity & Hardware Node Addressing**: End-to-end framed wireless transmission with 16 hardware node addresses (`0x00–0x0F`) and IEEE 802.3 `CRC32` verification, silent bad-frame rejection, power-on dual-LED address self-reporting, and periodic wireless link self-recovery.
- **Rugged Commercial Aluminum Enclosure**: Sandblasted anodized aluminum housing with integrated wall-mount flanges, 4-bolt locking aviation connectors (`WEIGHT` / `POWER`), stainless power pushbutton (`SWITCH`), gold `SMA-K` antenna bulkhead (`RF`), and panel `RX` / `TX` status LEDs.

---

## 2. External Interfaces & Functional Architecture

### 2.1 External Enclosure Interfaces

| Silkscreen Label | Position | Physical Connector / Element | Functional Description |
|---|---|---|---|
| **`RF`** | Rear (Left) | Gold `SMA-K` female bulkhead | 2.4 GHz `50 Ω` external RF antenna port (tighten antenna before power-on) |
| **`2.4G/WIFI`** | Rear (Right) | Reserved cutout w/ rubber dust plug | Reserved Wi-Fi expansion antenna port (unused on this variant; factory dust-sealed) |
| **`RX`** | Right (Top) | Panel green LED indicator | Pulses `120 ms` when weighing telemetry queues for RF TX; boot address blink |
| **`TX`** | Right (Middle) | Panel blue LED indicator | Pulses `120 ms` when peripheral reply queues for RF TX; boot address blink |
| **`SWITCH`** | Right (Bottom) | Stainless latching power pushbutton | Master gateway DC power ON / OFF control |
| **`WEIGHT`** | Front (Left) | 4-bolt circular aviation receptacle | Weighing scale / sensor serial interface (RS232 / RS485, standard configurable baud rate) |
| **`POWER (DC12~24V)`** | Front (Right) | 4-bolt circular aviation receptacle | Main DC power input (`DC 12–24 V` nominal, reverse-polarity & PTC protected) |

### 2.2 System Functional Architecture

```mermaid
flowchart LR
    subgraph PWR["Wide-Input Power Management & Protection"]
        IN["POWER Aviation (DC 12-24V) / SWITCH"] --> PROT["Resettable PTC + Reverse-Polarity Protection"] --> PMIC["Wide-Input DC-DC Power IC + Low-Noise LDO"]
    end

    subgraph CORE["Commercial MCU & Protocol Engine"]
        MCU["High-Performance Dual-Core MCU (RTOS FW V2.0)"]
        ADDR["16-Group Hardware Node Address (0x00-0x0F)"] --> MCU
        MCU --> LEDS["Panel Status LEDs (RX Green / TX Blue)"]
    end

    subgraph RF["2.4 GHz Wireless RF Subsystem"]
        RFM["Commercial-grade 2.4 GHz FHSS RF Module\n(20 dBm · PA/LNA · SMA-K Antenna)"]
    end

    subgraph SER["Quad Commercial Serial Subsystem"]
        HUB["4-Channel Commercial UART Controller (1536 B FIFO/ch)"] <--> PHY["RS232 / RS485 Dual-PHY Transceivers\n(Auto-DIR · 120 Ω Term · ESD Guard)"] <--> PORTS["WEIGHT Aviation / Bi-Dir Peripheral / Expansion Ports"]
    end

    PMIC -->|"Regulated Power"| MCU
    PMIC -->|"Regulated Power"| RFM
    PMIC -->|"Regulated Power"| HUB
    MCU <-->|"Internal Control & Data Bus"| RFM
    MCU <-->|"Serial Bus + Auto-DIR Control"| HUB
```

---

## 3. Technical Specifications

### 3.1 System & Processing

| Parameter | Specification |
|---|---|
| **Main Processor** | Next-generation high-performance dual-core MCU engineered for parallel processing & real-time control |
| **Memory Capacity** | Generous non-volatile storage & ample high-speed RAM for high-concurrency multi-channel buffering |
| **Embedded Platform** | Real-time multi-tasking OS (RTOS), factory-loaded `V2.0` gateway communication firmware |
| **Reliability Features** | Hardware watchdog timer, stale/incomplete frame cleanup, periodic wireless link self-recovery |

### 3.2 2.4 GHz Wireless RF Specifications

| Parameter | Specification |
|---|---|
| **RF Architecture** | Commercial-grade 2.4 GHz wireless transceiver module with integrated PA & LNA RF front-end |
| **Modulation / Anti-Jamming** | GFSK + **FHSS Automatic Frequency Hopping** (resists co-channel Wi-Fi / BLE interference) |
| **Frequency Band** | `2400 – 2518 MHz` (2.4 GHz ISM unlicensed band; default reference frequency `2400 MHz`) |
| **Max Transmit Power** | **`20 dBm` (`~100 mW`)**, configurable `10 – 20 dBm` (full-power factory default) |
| **Receive Sensitivity** | **`-102 dBm`** @ `250 kbps` air data rate |
| **Air Data Rate** | `250 kbps / 1 Mbps / 2 Mbps` (`250 kbps` factory default for optimal range & link margin) |
| **Operating Mode** | Full-duplex transparent transmission; automatic `10 min` RF link refresh for continuous stability |
| **Reference Range** | **`~2.5 km`** (clear line-of-sight, `20 dBm`, `250 kbps`, `5 dBi` antenna, `2.5 m` elevation) |
| **Antenna Interface** | External gold `SMA-K` bulkhead (female center pin), `50 Ω` impedance |
| **Wireless Expansion** | Reserved `Wi-Fi` antenna cutout (unused on standard variant; factory dust-sealed) |

### 3.3 Commercial Serial Interfaces

| Parameter | Specification |
|---|---|
| **Serial Architecture** | Dedicated 4-channel commercial UART controller with `1536 B` hardware FIFO buffer per channel |
| **Physical Layers** | Hardware-selectable **RS232** or **Half-Duplex RS485** on each channel |
| **RS485 Bus Features** | Hardware automatic TX/RX direction control, onboard `120 Ω` bus termination & series limiting |
| **Port Protection** | Commercial ESD transient voltage suppression on all serial lines |
| **Standard Channel Profile** | **Weighing Channel (`WEIGHT`)**: multi-protocol scale telemetry uplink<br>**Bi-Dir Peripheral Channel**: downlink command & idle-framed response<br>**Expansion Channels (2×)**: reserved for additional field peripherals (standard configurable baud rates) |

### 3.4 Power Management & Protection

| Parameter | Specification |
|---|---|
| **Nominal Input Voltage** | **`DC 12 – 24 V`** via front `POWER` circular aviation connector and side `SWITCH` |
| **Wide-Input Tolerance** | Internal commercial DC power management tolerates **`7 V – 33 V DC`** supply fluctuations |
| **Input Protection** | Multi-branch resettable over-current protection (PTC) + reverse-polarity protection |
| **Power Conversion** | High-efficiency wide-input DC-DC power management IC + low-noise LDO regulator |
| **Typical Consumption** | At 12 V DC: RX idle `~1.1 W` (`~92 mA`), 20 dBm TX peak `~1.7 W` (`~138 mA`) |
| **Internal Aux Power** | Dual internal fused pass-through auxiliary outputs (`1.5 A` max per channel) for field instruments |

### 3.5 Mechanical, Environmental & Addressing

| Parameter | Specification |
|---|---|
| **Enclosure & Mounting** | Sandblasted anodized aluminum alloy housing, 4 recessed hex cover screws, slotted wall-mount ears |
| **Node Addressing** | Internal 4-bit DIP switch supporting `16` independent hardware node addresses (`0x00 – 0x0F`) |
| **Environmental Ratings** | Operating temp **`-40 °C ~ +85 °C`**, storage `-40 °C ~ +125 °C`, `10% – 90% RH` non-condensing |

---

## 4. Application Channels, Protocol & LED Diagnostics

### 4.1 Wireless Data Integrity Mechanism

```text
+-------------------+-------------------+-------------------+------------------------+----------------------+
| Frame Sync Header | Node Address      | Channel Type      | Application Payload    | IEEE 802.3 CRC32     |
| Fixed Sync Prefix | 16 HW IDs (0-15)  | Scale / Bi-Dir    | 0 ... 512 Bytes        | 32-Bit Checksum      |
+-------------------+-------------------+-------------------+------------------------+----------------------+
```

- **CRC32 Protection & Multi-Node Isolation**: Every wireless packet carries a hardware node address and a 32-bit IEEE 802.3 `CRC32` checksum; single-bit errors or packets addressed to other nodes are silently discarded to prevent cross-talk.
- **Multi-Scale Framing Compatibility**: The `WEIGHT` channel natively identifies complete frames from mainstream weighing indicators (standard `\r` / `\r\n`, JJ series, and EZ series protocols) and clears stale incomplete fragments after `500 ms`.
- **Bidirectional Control Routing**: Validated wireless commands are delivered to the peripheral serial port with automatic RS485 turn-around; peripheral responses are aggregated after `30 ms` bus idle time and returned wirelessly.

### 4.2 Panel LED Status Guide

| Operating Phase | `RX` (Green LED) | `TX` (Blue LED) | Status Meaning |
|---|---|---|---|
| **Power-On Self-Test** | Sync `1 s` ON / `1 s` OFF, `N` blinks | Sync `1 s` ON / `1 s` OFF, `N` blinks | Reports hardware DIP node address decimal value `N` (`0–15`) |
| **Normal Operation** | `120 ms` pulse | — | Complete weighing frame captured and queued for wireless TX |
| **Normal Operation** | — | `120 ms` pulse | Peripheral serial response captured and queued for wireless TX |

---

## 5. Field Installation & Operating Guidelines

1. **Connect Antenna First**: Always tighten a matched `2.4 GHz 50 Ω` antenna onto the rear `RF` (`SMA-K`) port prior to power-on transmission to ensure optimal RF range and protect the RF power amplifier.
2. **DC Power Wiring**: Supply clean `DC 12–24 V` commercial DC power through the front `POWER` aviation receptacle, ensure the locking collar is secured, and actuate the side `SWITCH` to power on.
3. **RS485 Bus Termination**: Onboard `120 Ω` bus termination is enabled for point-to-point or end-of-line deployment; consult technical support for termination matching if installing mid-bus on a multi-drop RS485 network.
4. **Dust-Seal Integrity**: Keep the factory rubber dust plug firmly seated in the unused rear `Wi-Fi` cutout to protect internal electronics from field dust and moisture.
