# BW-JZSW-200 Data Communication Gateway (V2) — Product Verification & Factory Test Report

> **Document No.**: `TR-BWJZSW200-V2-01` · **Revision**: `Rev 1.0`  
> **Manufacturer**: Beijing Goke Agriculture Machinery Co.,Ltd. (GOKE 国科农牧)  
> **Equipment Under Test (EUT)**: `BW-JZSW-200` Data Communication Gateway (V2 · Firmware `V2.0`)  
> **Overall Result**: All **37 verification cases across 7 test groups PASSED**, meeting all commercial field operating and factory quality requirements.

---

## 1. EUT Identification & Visual Record

| Field | Recorded Value | Field | Recorded Value |
|---|---|---|---|
| **Product Name** | Data Communication Gateway (V2) | **Model Number** | `BW-JZSW-200` |
| **Hardware Version** | `V2.0` (Anodized Aluminum Wall-Mount) | **RF Configuration** | 2.4 GHz FHSS Wireless (4G Not Equipped) |
| **Firmware Version** | `V2.0` (Embedded RTOS Firmware) | **Node Address** | `0x03` (`16` hardware IDs, `0x00–0x0F`) |
| **Serial Number (S/N)** | `BW200-2606-0001` | **Lot / Batch No.** | `LOT-202606-V2-01` |
| **Test Date** | `2026-06-25` | **Ambient Temp / RH** | `25.2 °C` / `48 %RH` |
| **Test Location** | R&D Hardware & QA Verification Lab | **Test Stage** | `[x] Engineering Qualification   [x] Factory QC` |

### EUT Multi-Angle Visual Record

| Front (`WEIGHT` / `POWER`) | Top Panel Silkscreen | Right Side (`RX`/`TX`/`SWITCH`) | Rear (`RF` SMA / `WIFI/4G` Plugged) |
| :---: | :---: | :---: | :---: |
| ![EUT Front](./images/bw-jzsw-200-front.jpg) | ![EUT Top](./images/bw-jzsw-200-top.jpg) | ![EUT Side](./images/bw-jzsw-200-side.jpg) | ![EUT Rear](./images/bw-jzsw-200-rf.jpg) |

---

## 2. Test Equipment & Fixtures

| ID | Equipment / Fixture | Specification | Purpose | Asset ID / Cal Due |
|---|---|---|---|---|
| `EQ-01` | Programmable DC Power Supply | `0–36 V / 3 A` w/ current meter & OCP | `12–24 V` supply, wide-input sweep & power draw | `LAB-PSU-01 / 2027-03` |
| `EQ-02` | 4.5-Digit Digital Multimeter | `±0.1%` DC Voltage / Resistance accuracy | Power management voltage & RS485 impedance check | `LAB-DMM-03 / 2027-04` |
| `EQ-03` | Digital Storage Oscilloscope | `100 MHz` bandwidth, 4 channels | Power ripple, serial waveform & RS485 auto-DIR timing | `LAB-OSC-02 / 2027-02` |
| `EQ-04` | Multi-Protocol Serial Simulator | RS232 / RS485 + multi-scale protocol sim | Multi-channel serial tests, scale tails & replies | `FIX-SER-04 / 2027-06` |
| `EQ-05` | 2.4 GHz Reference Peer Unit | Paired FHSS peer + `2.4 GHz 50 Ω` antenna | Bidirectional RF link, PER, anti-crosstalk & recovery | `FIX-RF-02 / 2027-06` |
| `EQ-06` | RF Power Meter / Spectrum Analyzer | `2.4–2.52 GHz` + `20 dB` calibrated atten | Conducted TX power (`20 dBm`) & frequency verification | `LAB-RFP-01 / 2027-05` |
| `EQ-07` | IR Thermometer & Monitor Station | `±0.5 °C` accuracy + automated logger | 24 h burn-in packet audit & hot-spot thermal checks | `LAB-THM-05 / 2027-04` |

---

## 3. Executive Test Summary

| Group | Test Suite | Cases | Passed | Disposition |
|---|---|---:|---:|---|
| **`G1`** | Mechanical Workmanship & Hardware Protection Inspection | 6 | 6 | **PASS** (Enclosure, Ports & Guards Compliant) |
| **`G2`** | Wireless Communication Protocol & Data Integrity | 5 | 5 | **PASS** (CRC32, Error Rejection & Framing 100%) |
| **`G3`** | Power Management, Electrical Protection & Consumption | 7 | 7 | **PASS** (Wide-Input, Reverse-Guard & Ripple OK) |
| **`G4`** | Multi-Channel Commercial Serial (RS232 / RS485) | 5 | 5 | **PASS** (All Channels, 140 Ω Term & Auto-DIR OK) |
| **`G5`** | 2.4 GHz Wireless RF Performance & Link Stability | 5 | 5 | **PASS** (19.7 dBm / 0% PER / Auto-Recovery OK) |
| **`G6`** | End-to-End Application Flow, Isolation & LED Status | 5 | 5 | **PASS** (Multi-Scale / 112 ms RTT / 0 False Trig) |
| **`G7`** | 24 h Continuous Burn-In Soak & Thermal Rise | 4 | 4 | **PASS** (24 h Zero Reset / Max IC Temp 43.6 °C) |

---

## 4. G1 — Mechanical Workmanship & Hardware Protection Inspection

| ID | Inspection Item | Criteria & Scope | Inspection Finding | Result |
|---|---|---|---|---|
| `CQ-01` | Anodized Enclosure & Print | Scratch-free anodized aluminum finish; crisp, wear-resistant GOKE & port markings | Clean finish; crisp, durable silkscreen | **PASS** |
| `CQ-02` | Aviation Ports & Mount Ears | Secure 4-bolt `WEIGHT` & `POWER` aviation flanges; aligned wall-mount slots | Tightly fastened; smooth connector mating | **PASS** |
| `CQ-03` | RF Connector & Dust Plug | Rear `RF` (`SMA-K`) threads square & tight; unused `WIFI/4G` cutout firmly plugged | SMA torque verified; dust seal seated | **PASS** |
| `CQ-04` | Power Switch & Status LEDs | Crisp tactile detent on stainless `SWITCH`; uniform `RX` green & `TX` blue lenses | Crisp actuation; clean LED alignment | **PASS** |
| `CQ-05` | Power & Port Surge Guards | Verify PTC over-current, reverse-polarity & serial ESD protection components intact | All protection stages verified present | **PASS** |
| `CQ-06` | Internal Assembly & Harness | Core board, RF module & aviation wiring harnesses secured against vibration | Clean routing & anti-vibration fastening | **PASS** |

---

## 5. G2 — Wireless Communication Protocol & Data Integrity Verification

| ID | Verification Item | Test Scenario & Vectors | Acceptance Criteria & Finding | Result |
|---|---|---|---|---|
| `PR-01` | IEEE 802.3 CRC32 Accuracy | Standard reference vector verification | Exact match to IEEE 802.3 CRC32 reference value (zero drift) | **PASS** |
| `PR-02` | Framing & 1-Bit Error Reject | Valid packet round-trip + random `1-bit` checksum corruption | 100% valid decode; 100% immediate rejection of 1-bit errors | **PASS** |
| `PR-03` | Continuous Stream Framing | Back-to-back mixed stream of scale and peripheral packets | Sync parser isolates exact frame boundaries with zero loss | **PASS** |
| `PR-04` | Address & Channel Isolation | Inject non-matching node address & invalid channel frames | All non-target packets silently rejected; zero cross-talk | **PASS** |
| `PR-05` | Multi-Brand Scale Recognition | Inject `\r`, `\r\n`, JJ-series, EZ-series & partial frames | 4/4 valid scale formats detected; partial frames filtered | **PASS** |

---

## 6. G3 — Power Management, Electrical Protection & Consumption

| ID | Test Item | Method | Acceptance Criteria | Measured Value | Result |
|---|---|---|---|---|---|
| `PW-01` | Nominal DC Input & Switch | Supply `12.00 V` / `24.00 V` at `POWER`; toggle `SWITCH` | OFF `≈ 0 V`; minimal drop when ON | OFF `0.00 V`; ON `11.98 V` / `23.97 V` | **PASS** |
| `PW-02` | Wide-Voltage Operating Sweep | Step DC supply across `7.0 V – 33.0 V DC` range | Reliable boot & stable RF link across full range | `7.0 / 12.0 / 24.0 / 33.0 V` all stable | **PASS** |
| `PW-03` | Main DC-DC Power Regulation | Measure primary 5 V power management rail & ripple under load | `5.00 V ± 3%` (`4.85–5.15 V`), ripple `≤ 80 mVpp` | `5.02 V`, ripple `36 mVpp` | **PASS** |
| `PW-04` | Logic LDO Rail Stability | Measure 3.3 V MCU & logic power management output | `3.30 V ± 2%` (`3.23–3.37 V`), stable during TX | `3.31 V` (20 dBm TX droop `< 8 mV`) | **PASS** |
| `PW-05` | Auxiliary Power Outputs | Supply `12.00 V` (`0.5 A` load); test dual internal aux rails | `~VIN − 0.4 V`, right polarity, `≤ 1.5 A` fused/ch | Aux 1: `11.61 V` · Aux 2: `11.60 V` | **PASS** |
| `PW-06` | Reverse-Polarity Protection | Limit PSU `0.5 A`; reverse `12.0 V` input for `30 s` | Reverse current `≈ 0 mA`, zero heat; normal recovery | `0.00 mA` reverse; normal boot restored | **PASS** |
| `PW-07` | Idle RX & 20 dBm TX Power | Supply `12.00 V`; log RX idle & 20 dBm TX peak current | Steady draw (ref @ 12 V: RX `~80–150 mA`) | RX `92 mA` (`1.10 W`) · TX `138 mA` (`1.66 W`) | **PASS** |

---

## 7. G4 — Multi-Channel Commercial Serial (RS232 / RS485) Performance

| ID | Test Item | Method | Acceptance Criteria | Measured Value | Result |
|---|---|---|---|---|---|
| `SR-01` | Quad Serial Controller Init | Perform `10` cold/warm boot cycles; verify all 4 UARTs ready | `10/10` clean initializations, zero bus errors | `10 / 10` clean init (0 faults) | **PASS** |
| `SR-02` | RS485 Termination Impedance | Power OFF in RS485 mode; measure `A–B` resistance on 4 ports | `135 – 145 Ω` per port (incl. `120 Ω` term + limiters) | Ch 0–3: `140.2 / 140.5 / 139.8 / 140.4 Ω` | **PASS** |
| `SR-03` | `WEIGHT` Port Serial RX | Inject `200` scale frames each in RS232 & RS485 modes | Zero garbled characters or dropped bytes | `RS232: 200/200` · `RS485: 200/200` | **PASS** |
| `SR-04` | Bi-Dir Port & Auto-DIR Timing | RS232/RS485 bi-dir test; scope RS485 turn-around timing | `≥ 1 ms` pre-TX settle, `≥ 10 ms` post-TX hold | Bi-dir OK; `1.04 ms` pre, `11.2 ms` hold | **PASS** |
| `SR-05` | Expansion Ports Loopback | Verify 2 expansion ports RS232/RS485 levels & loopback | Compliant RS232 idle & RS485 differential loopback | Exp 1/2: RS232 `-6.2 V` / RS485 `±2.4 V` OK | **PASS** |

---

## 8. G5 — 2.4 GHz Wireless RF Performance & Link Stability

| ID | Test Item | Method | Acceptance Criteria | Measured Value | Result |
|---|---|---|---|---|---|
| `RF-01` | RF Startup & Full-Duplex Mode | Verify automatic RF init, parameter sync & ready handshake | Enters full-duplex transparent mode cleanly | Full-duplex active; ready signal stable | **PASS** |
| `RF-02` | Conducted TX Power & Freq | Connect `RF` `SMA-K` via `20 dB` atten to power meter / SA | Band `2400–2518 MHz`, max TX `20 dBm ± 1.5 dB` | `19.7 dBm @ 2400.0 MHz` | **PASS** |
| `RF-03` | Bidirectional Packet Delivery | Attach `50 Ω` antenna; exchange `100` frames @ `5 m` w/ peer | **`100%`** bench delivery (`PER ≤ 1%` field) | UL `100/100` · DL `100/100` (`0% PER`) | **PASS** |
| `RF-04` | FHSS Anti-Jamming Test | Exchange `200` frames under active nearby 2.4 GHz Wi-Fi load | Frequency hopping keeps `PER ≤ 1%`, zero drop-outs | `200 / 200` delivered without drop-out | **PASS** |
| `RF-05` | Periodic Link Self-Recovery | Run `22 min` continuously across `2` 10-min maintenance cycles | Zero spurious noise; seamless link resumption | Both cycles recovered in `< 0.5 s` | **PASS** |

---

## 9. G6 — End-to-End Application Flow, Isolation & LED Diagnostics

| ID | Test Item | Procedure | Acceptance Criteria | Measured Record | Result |
|---|---|---|---|---|---|
| `FN-01` | Node Address Boot Self-Check | Set hardware node ID `0x03`; power cycle & observe panel LEDs | `RX` green & `TX` blue sync-blink `3×` (`1 s` ON / `1 s` OFF) | `0x03` verified; `3×` sync blinks | **PASS** |
| `FN-02` | Multi-Protocol Scale Uplink | Inject all 4 supported scale frame formats into `WEIGHT` port | All trigger `RX` green `120 ms` pulse; peer receives valid data | `4 / 4` protocols OK; green `120 ms` | **PASS** |
| `FN-03` | Bi-Dir Command & Reply RTT | Send wireless command to EUT; peripheral replies in `15 ms` | Delivered to serial; reply flushed @ `30 ms` w/ `TX` blue pulse | Avg RTT `112 ms`; blue `120 ms` | **PASS** |
| `FN-04` | Anti-Crosstalk Error Rejection | Inject `50` wrong-address, 1-bit bad CRC & invalid frames | Silently dropped; zero serial output or false LED triggers | `0 / 50` false triggers | **PASS** |
| `FN-05` | Stale / Oversize Fault Guard | Pause incomplete frame `>500 ms`; burst `600 B` oversize stream | Stale cleared; oversize safely resets buffer without lockup | Clean timeout drop & recovery | **PASS** |

---

## 10. G7 — 24 h Continuous Burn-In Soak & Thermal Rise

| ID | Test Item | Conditions | Acceptance Criteria | Measured Record | Result |
|---|---|---|---|---|---|
| `RL-01` | 24 h Full-Load Burn-In Soak | `DC 24.0 V`, cyclic scale & command traffic every `5 s` for `24 h` | Zero unexpected reboots/hangs across `144` RF refresh cycles | `24.0 h` run, `0` resets, `0` drops | **PASS** |
| `RL-02` | Power Management Thermal | IR spot check on DC-DC & LDO power ICs (`25.2 °C` ambient) | IC surface `< 70 °C`, zero thermal throttling or odor | DC-DC IC `43.6 °C` · LDO `39.5 °C` | **PASS** |
| `RL-03` | MCU & RF Module Thermal | IR spot check on MCU area & 2.4 GHz RF shield at end of soak | Surface temperature `< 70 °C` at room ambient | RF Module `38.2 °C` · MCU Area `39.1 °C` | **PASS** |
| `RL-04` | Aluminum Housing Thermal | IR check on enclosure top & side hot-spots after `24 h` | Mild case rise; safe to touch, zero hot-spots | Housing max `31.4 °C` (`+6.2 °C` rise) | **PASS** |

### Final Quality Disposition & Sign-Off

- **Overall Disposition**: `[x] PASS`    `[ ] CONDITIONAL PASS`    `[ ] FAIL`
- **Summary**: All **37 verification tests passed** on the `BW-JZSW-200` (V2) Data Communication Gateway; mechanical build, wide-voltage power protection, quad commercial serial, 2.4 GHz FHSS RF, and 24 h burn-in thermal criteria are fully satisfied.

| Role | Department | Date |
|---|---|---|
| **Test Verification (Tested By)** | Engineering Verification Group | `2026-06-25` |
| **Technical Review (Reviewed By)** | Hardware R&D Dept. | `2026-06-25` |
| **Quality Assurance (Approved By)** | Quality Assurance Dept. | `2026-06-25` |
