# ESP32-P4 Sensor Fusion Project — Hardware Design Document

> **Status:** Hardware build complete; firmware milestones 1–2 implemented
> (IMU driver, P4↔C3 SPI link, VQF fusion at 200 Hz, C3 TCP stream) — see
> [`fusionhost/`](fusionhost/) for firmware, build and flash instructions.
> **Last updated:** 2026-08-20

---

## 1. Project Overview

A sensor-fusion system running a neural network on the **ESP32-P4** for high-rate
rotation estimation (target: **180+ Hz orientation fusion output**, configured
at **200 Hz**).

**System roles:**

| Component | Role |
|---|---|
| **ESP32-P4** (WT9932P4-TINY dev board) | Main compute: SPI host for both peripherals, runs sensor fusion + neural network inference |
| **ESP32-C3** | Wireless modem (SPI slave device), also monitors LiPo battery voltage via its ADC |
| **ICM-42688-P** | 6-axis IMU (gyro + accel), SPI slave at up to 24 MHz, up to 32 kHz ODR |
| **SD card slot** | Soldered on P4 board (4-line SDIO) — pins must not be repurposed |
| **Adafruit INA219** | I2C breakout on C3 bus (GPIO8/9, addr 0x40) — monitors P4 + IMU power |
| **LiPo battery (3.7 V)** | System power; voltage tracked on C3 side via resistor divider |

**Topology:**

```mermaid
flowchart TD
    BAT[LiPo 3.7V Battery] -->|voltage divider| C3
    P4[ESP32-P4<br/>WT9932P4-TINY] -->|GP-SPI2 master<br/>4-wire SPI| C3[ESP32-C3<br/>SPI slave + modem]
    P4 -->|GP-SPI3 master<br/>4-wire SPI| IMU[ICM-42688-P<br/>IMU]
    IMU -->|INT1 data-ready| P4
    P4 -->|SDIO 4-line| SD[SD Card slot]
    C3 -->|I2C (GPIO8/9)| INA[Adafruit INA219]
```

Two **independent SPI buses** on the P4 — the IMU and C3 never contend for bus
time. This is critical because the IMU needs a high, regular ODR (≥1.6 kHz)
for the 180+ Hz fusion output. Both links are handled by the P4's SPI
controllers + GDMA; **no programmable-I/O (PIO) block is involved** — pin
routing uses the GPIO Matrix (the P4 equivalent of PIO routing).

---

## 2. Hardware Platform

### 2.1 ESP32-P4 Dev Board — WT9932P4-TINY (Wireless-tag)

- ESP32-P4: dual-core RISC-V @ 400 MHz; **the on-chip PPA is a pixel
  processing accelerator (scale/rotate/mirror/blend), not a neural-network
  engine** — NN inference runs on the CPU's 128-bit vector ALU via ESP-NN
  int8 SIMD kernels
- 768 KB HP L2MEM @200 MHz; in-package PSRAM (16/32 MB per chip variant,
  DDR @250 MHz) — not required for the current firmware
- Two Type-C ports: **HUSB** (USB Serial/JTAG debug, GPIO24–25) and **FUSB** (USB 2.0 OTG, GPIO26–27)
- SD card footprint on the back (4-line SDIO) — **soldered by user**; used by
  the P4 firmware to record raw IMU + VQF training data at 2 kHz
- MIPI DSI/CSI FPC connectors (unused in this project)
- All pins on two 2.54 mm headers (left + right)

### 2.2 Board Pin Constraints

The following P4 GPIOs are **NOT broken out** on either header and cannot be used:

```
GPIO0, GPIO1, GPIO7, GPIO8, GPIO24, GPIO25, GPIO35, GPIO51, ...
```

In particular, **GPIO7 and GPIO8 are missing** — these are the IO MUX fixed pins
for SPI2's CS and MOSI signals, so the recommended high-speed SPI2 pin mapping
from the ESP32-P4 datasheet cannot be used. All SPI signals must go through the
**GPIO Matrix** instead (fully supported; latency impact negligible at our speeds).

### 2.3 Reserved Pins — DO NOT USE

**SD card (soldered slot, 4-line SDIO):**

| GPIO | SD Function | Header |
|---|---|---|
| IO39 | DATA0 | Left pin 10 |
| IO40 | DATA1 | Right pin 24 |
| IO43 | CLK | Right pin 23 |
| IO44 | CMD | Right pin 22 |
| IO45 | DATA4 | Right pin 21 |
| IO46 | DATA5 | Right pin 20 |
| IO47 | DATA6 | Right pin 19 |
| IO48 | DATA7 | Right pin 18 |

**UART0 / strapping (debug console, keep free):**

| GPIO | Function | Header |
|---|---|---|
| IO37 | UART0 TXD, strapping | Left pin 12 |
| IO38 | UART0 RXD, strapping | Left pin 11 |
| IO36 | Strapping | Left pin 13 |
| IO34 | Strapping (JTAG source) | Left pin 15 |

**JTAG (optional, repurposable if needed):**

| GPIO | JTAG | Header |
|---|---|---|
| IO2 | MTCK/MTDO | Right pin 12 |
| IO3 | MTMS | Right pin 11 |
| IO4 | MTDI | Right pin 10 |
| IO5 | MTCK | Right pin 9 |

> Note: the HUSB Type-C port provides USB Serial/JTAG (OpenOCD + console) on
> dedicated pins GPIO24–25, so header JTAG pins are *not required* for debugging.
> They were kept free for safety but may be repurposed.

---

## 3. SPI Bus Architecture

### 3.1 Why Two Separate Buses

- The IMU needs **≥1.6 kHz ODR** for the 180+ Hz rotation fusion pipeline
  (configured at **2 kHz**).
- Sharing a bus with the C3 modem (bulk transfers, unpredictable latency)
  would risk missing IMU read deadlines and FIFO overflows.
- The P4 has two independent general-purpose SPI controllers, each with its
  own DMA channel, so there is zero hardware contention between buses.

### 3.2 Bus 1: GP-SPI2 → ESP32-C3 (modem link)

| Parameter | Value |
|---|---|
| P4 role | Master (GP-SPI2 controller) |
| C3 role | Slave (its SPI2 controller) |
| Mode | Standard SPI, 2-line full-duplex (MOSI + MISO) |
| Max clock | C3 slave limit = 60 MHz (run at **40 MHz** over GPIO Matrix) |
| Pin routing | All via GPIO Matrix (SPI2 IO MUX pins GPIO7/8 not available) |

**Wiring (P4 right header → C3):**

| Signal | P4 GPIO | P4 Header | C3 GPIO (default SPI2 pins) |
|---|---|---|---|
| CLK | **IO15** | Right pin 1 | GPIO6 (FSPICLK) |
| MOSI | **IO14** | Right pin 2 | GPIO7 (FSPID) |
| MISO | **IO13** | Right pin 3 | GPIO2 (FSPIQ) |
| CS | **IO12** | Right pin 4 | GPIO10 (FSPICS0) |
| GND | GND | Right pin 27 | GND |

> The C3 side may also remap its SPI2 signals via its own GPIO Matrix to
> whatever pins its module breaks out, if the default pins above are unavailable.
> Both sides support GPIO Matrix remapping.

**Other C3 connections:**

| Signal | C3 Pin | Purpose |
|---|---|---|
| Battery divider output | **GPIO3** (ADC1_CH3, "A3") | LiPo voltage tracking |

**Wire protocol (implemented):** fixed-size **48-byte full-duplex frames** —
the P4 pushes an orientation frame (timestamp, `quat_a`=VQF, `quat_b`=NN,
inference time, flags) while the C3 simultaneously returns its status frame
(battery mV, Wi-Fi/TCP state, free heap, TCP client count). CRC-16/CCITT on
both directions. Definition: `fusionhost/shared/fusion_link_proto.h`.

### 3.3 Bus 2: GP-SPI3 → ICM-42688-P (IMU)

| Parameter | Value |
|---|---|
| P4 role | Master (GP-SPI3 controller) |
| IMU role | SPI slave (always) |
| Mode | Standard 4-wire SPI, **SPI mode 0** (CPOL=0, CPHA=0) |
| Max clock | **24 MHz** (IMU datasheet limit) |
| Pin routing | All via GPIO Matrix (GP-SPI3 has no fixed IO MUX pins) |

**Wiring (P4 left header → IMU):**

| Signal | P4 GPIO | P4 Header | IMU Pin |
|---|---|---|---|
| CLK | **IO16** | Left pin 1 | Pin 13 (AP_SCLK) |
| MOSI (SDI) | **IO17** | Left pin 2 | Pin 14 (AP_SDI) |
| MISO (SDO) | **IO18** | Left pin 3 | Pin 1 (AP_SDO) |
| CS | **IO19** | Left pin 4 | Pin 12 (AP_CS) |
| INT1 | **IO20** | Left pin 5 | Pin 4 (INT1/INT) |
| GND | GND | Left pin 9 | Pin 6 (GND) |

> Also connect IMU VDD (pin 8) to 3.3 V and VDDIO (pin 5) to 3.3 V. All three
> devices in this system run at 3.3 V logic — no level shifting needed.

### 3.4 Full Pin Map — P4 Board Usage

**Left header (J4):**

| Pin | GPIO | Assignment |
|---|---|---|
| 1 | IO16 | SPI3 CLK → IMU |
| 2 | IO17 | SPI3 MOSI → IMU |
| 3 | IO18 | SPI3 MISO → IMU |
| 4 | IO19 | SPI3 CS → IMU |
| 5 | IO20 | IMU INT1 (data-ready) |
| 6 | IO21 | free |
| 7 | IO22 | free |
| 8 | IO23 | free |
| 9 | GND | — |
| 10 | IO39 | **SD DATA0 — do not use** |
| 11 | IO38 | UART0 RXD (debug) |
| 12 | IO37 | UART0 TXD (debug) |
| 13 | IO36 | strapping — free after boot |
| 14 | GND | — |
| 15 | IO34 | strapping — free after boot |
| 16 | IO33 | free |
| 17 | IO32 | free |
| 18–23 | IO26–31 | free (IO26/27 = FUSB OTG if used) |
| 24 | LDO_VO4 | SD card power |
| 25 | 3.3V | power out |
| 26 | GND | — |
| 27 | 5V | power in |

**Right header:**

| Pin | GPIO | Assignment |
|---|---|---|
| 1 | IO15 | SPI2 CLK → C3 |
| 2 | IO14 | SPI2 MOSI → C3 |
| 3 | IO13 | SPI2 MISO → C3 |
| 4 | IO12 | SPI2 CS → C3 |
| 5 | IO11 | free |
| 6 | IO10 | free |
| 7 | IO9 | free |
| 8 | IO6 | free |
| 9–12 | IO5–2 | JTAG — kept free |
| 13–17 | IO54, 53, 52, 50, 49 | free |
| 18 | IO48 | **SD DATA7 — do not use** |
| 19 | IO47 | **SD DATA6 — do not use** |
| 20 | IO46 | **SD DATA5 — do not use** |
| 21 | IO45 | **SD DATA4 — do not use** |
| 22 | IO44 | **SD CMD — do not use** |
| 23 | IO43 | **SD CLK — do not use** |
| 24 | IO40 | **SD DATA1 — do not use** |
| 25 | IO41 | free |
| 26 | IO42 | free |
| 27 | GND | — |

---

## 4. IMU Details — ICM-42688-P

| Parameter | Value |
|---|---|
| Gyro noise | 2.8 mdps/√Hz |
| Accel noise | 70 µg/√Hz |
| Max ODR | **32 kHz** (gyro + accel) |
| FIFO | 2 KB (batches samples, reduces SPI traffic) |
| SPI | Slave only, 4-wire, mode 0, MSB first, **max 24 MHz** |
| SPI read | ≥16 clocks: 1 byte addr (bit7=R/W, bits6:0=reg), then data |
| SPI write | 16 clocks: 1 byte addr + 1 byte data |
| Voltage | VDD 1.71–3.6 V, VDDIO 1.71–3.6 V (use 3.3 V) |

**ODR selection for this project:**

| Requirement | Choice |
|---|---|
| Min needed | ≥1.6 kHz (for 180+ Hz fusion) |
| **Configured** | **2 kHz** (ODR code 5, Low-Noise mode) — ~2.5x margin |
| Headroom | 4 kHz (code 4) or 8 kHz (code 3) available if needed |

**Full-scale selection (implemented):** gyro **±2000 dps**, accel **±16 g**,
both in **20-bit hires FIFO format** (20-byte packets; only ±2000 dps /
±16 g are valid in this mode). LSB = 16 g / 2¹⁹ and 2000 dps / 2¹⁹.

At 2 kHz ODR, a full FIFO packet (hires 20 B) yields ~40 KB/s SPI traffic —
under 3% of the 24 MHz bus capacity, so FIFO draining is trivially scheduled.

**Register map notes (bank 0, verified against DS-000347 Rev 1.9):**
`DEVICE_CONFIG` 0x11 · `INT_CONFIG` 0x14 · `FIFO_CONFIG` 0x16 ·
`FIFO_COUNTH/L` 0x2E/0x2F · `FIFO_DATA` 0x30 · `INTF_CONFIG0` 0x4C ·
`PWR_MGMT0` 0x4E · `GYRO_CONFIG0` 0x4F · `ACCEL_CONFIG0` 0x50 ·
`FIFO_CONFIG1` 0x5F · `FIFO_CONFIG2` 0x60 · `INT_CONFIG1` 0x64 ·
`INT_SOURCE0` 0x65 · `WHO_AM_I` 0x75 (=0x47) · `REG_BANK_SEL` 0x76.

**Data flow:** IMU samples at 2 kHz → FIFO accumulates → **INT1 fires at the
16-record watermark** (~8 ms) → P4 reads the FIFO via SPI3 (GDMA burst) →
sensor fusion + NN on P4 → rotation output at 200 Hz → send state to C3 over
SPI2.

---

## 5. ESP32-C3 Details

| Parameter | Value |
|---|---|
| Role | SPI slave device + wireless modem (Wi-Fi/BLE) |
| SPI controller | SPI2 (general purpose) |
| Slave max clock | **60 MHz** (link runs at 40 MHz from the P4) |
| Supported slave modes | 2-line full-duplex (standard SPI); 1/2/4-line half-duplex |
| Default SPI2 pins | CLK=GPIO6, MOSI=GPIO7, MISO=GPIO2, CS=GPIO10 (remappable via GPIO Matrix) |
| ADC for battery | ADC1, 12-bit, factory-calibrated (GPIO3) |
| I2C master | I2C0, SDA=GPIO8, SCL=GPIO9 — drives the Adafruit INA219 breakout |
| Wi-Fi | 802.11 b/g/n, 2.4 GHz, 1T1R, up to 150 Mbps PHY — output stream (~200 Hz × ~150 B ≈ 30 KB/s) is negligible |

> **Protocol choice:** Standard SPI full-duplex (MOSI + MISO simultaneously) is
> used between P4 and C3. Dual/Quad SPI (half-duplex command-response) is
> technically supported by both controllers but requires complex transaction
> format coordination and offers no benefit for this application. Octal SPI is
> NOT supported by the C3.

> **INA219:** the Adafruit breakout at the default I2C address 0x40 (A0=A1=GND)
> monitors only the P4 board and the IMU supply (not the C3 itself).  The
> firmware uses Adafruit's `#define` values for ranges/gains/calibration and
> the libdriver (MIT) implementation for the actual I2C bus glue — see
> `c3-firmware/components/ina219/ina219.c`.  Default Adafruit calibration is
> used (32 V bus, /8 gain, R_shunt = 0.1 Ω, calibration register 409).

---

## 6. Battery Voltage Monitoring (C3 Side)

A 3.7 V LiPo powers the system. The C3 tracks its voltage with a resistor
divider and its ADC.

### 6.1 Divider Design

```
 BAT+ ──┬── R1 (100k) ──┬── C3 GPIO3 (ADC1_CH3, "A3")
        │               │
     LiPo          R2 (200k)
    3.0–4.2 V          │
                       GND
```

| Component | Value |
|---|---|
| R1 (battery side) | **100 kΩ**, 1% |
| R2 (GND side) | **200 kΩ**, 1% |
| C_filter (ADC pin → GND) | 0.1 µF (recommended) |

### 6.2 Expected Readings

| Battery State | Voltage | Divider Out | ADC Count (12-bit, 3.3 V FS) |
|---|---|---|---|
| Full | 4.20 V | 2.80 V | ~3475 |
| Nominal | 3.70 V | 2.47 V | ~3063 |
| Low | 3.30 V | 2.20 V | ~2727 |
| Cutoff | 3.00 V | 2.00 V | ~2480 |

- Max output (2.80 V) is safely below the C3 ADC's **3.3 V range at 12 dB attenuation**
  (the C3 supports only `ADC_ATTEN_DB_0` and `ADC_ATTEN_DB_12` — DB_11 does
  not exist on this chip; verified against
  `esp_adc/esp32c2/.../adc_cali_line_fitting.c`).
- Divider current: **14 µA at 4.2 V** — negligible battery drain.
- The C3 ADC is factory-calibrated at 12 dB via eFuse — use
  `adc_cali_create_scheme_line_fitting` for accurate readings (currently a
  straightforward `raw/4095 × 3.3 × 1.5` is used; calibration follow-up).

### 6.3 Firmware Configuration (implemented)

```c
adc_oneshot_unit_init_cfg_t cfg = { .unit_id = ADC_UNIT_1, ... };
adc_oneshot_config_channel(unit, ADC_CHANNEL_3,
    (adc_oneshot_chan_cfg_t){ .atten = ADC_ATTEN_DB_12,
                              .bitwidth = ADC_BITWIDTH_12 });

uint32_t reading = 0;
adc_oneshot_read(unit, ADC_CHANNEL_3, &reading);
float battery_v = (reading / 4095.0f) * 3.3f * 1.5f;
// factor 1.5 = (R1 + R2) / R2 = (100k + 200k) / 200k
```

The C3 samples at **1 Hz** and reports battery voltage to the P4 in every
SPI status frame (also forwarded to TCP clients in the `diag` field).

---

## 6.4 Power Monitoring — Adafruit INA219 (C3 I2C)

The Adafruit INA219 breakout is wired to the C3 I2C bus:

| Signal | C3 GPIO | INA219 pin |
|---|---|---|
| SDA | **GPIO8** | SDA |
| SCL | **GPIO9** | SCL |
| VCC | 3.3 V | VCC |
| GND | GND | GND |
| A0/A1 | GND | address 0x40 |

The INA219 measures **only the P4 board and the IMU supply** (shunt between
the battery and the P4 + IMU rail) — the C3 itself is powered from the same
rail but its current is included in the measurement.  Readings are reported
in the SPI status frame at 1 Hz:

| Field | Source | Units |
|---|---|---|
| `ina_v_mv` | INA219 bus voltage register (datasheet §7.1) | mV |
| `ina_i_ua` | INA219 current register × cal LSB (1 mA, Adafruit `setCalibration_32V_2A`) | µA |
| `ina_p_mw` | INA219 power register × 20 mW (Adafruit default) | mW |

Adafruit library defaults used (no modifications): **32 V bus range, /8
gain, R_shunt = 0.1 Ω**, calibration register 409, **max measurable current
~3.2 A**.  Configuration bit values come from the Adafruit header
`#define`s; actual I2C bus glue is the libdriver implementation (MIT).

---

## 7. Debugging & Tooling

| Interface | Where | Use |
|---|---|---|
| **USB Serial/JTAG** | HUSB Type-C (GPIO24–25) | Flashing, console logs, OpenOCD/GDB breakpoints — primary debug path |
| UART0 | IO37/IO38 header pins | Alternate console if USB unavailable |
| GPIO JTAG | IO2–IO5 header pins | Optional external debugger — kept free, not required |
| FUSB OTG | GPIO26–27 | Unused; kept free |

The HUSB port covers all daily needs: flash, log, and GDB debugging of the
sensor fusion / NN pipeline. Firmware logs (expected at boot):

- P4: `ICM-42688-P ready`, `VQF initialized`, `fusion engine ready`,
  `SPI link to C3 ready`, `SD card mounted at /sdcard`, `recording started:
  <file> (marker=<UUID>)` / `recording stopped`, `mode = dual/single`.
- C3: Wi-Fi connect + IP, `INA219 ready at I2C addr 0x40`,
  `TCP server listening on port 8888`, client connect/disconnect events,
  control acks, every 5 s a diag line with batt/INA/Wi-Fi/TCP/heap.

---

## 8. Key Design Decisions Summary

| Decision | Rationale |
|---|---|
| Separate SPI buses for IMU and C3 | Guaranteed IMU ODR ≥1.6 kHz; no bus contention; independent DMA |
| GP-SPI3 for IMU, GP-SPI2 for C3 | GP-SPI2 via IO MUX pins was impossible (GPIO7/8 not broken out); both use GPIO Matrix |
| Standard full-duplex SPI (not Dual/Quad) | Simplest, best-documented ESP-IDF path; 60 MHz slave limit is plenty |
| IMU ODR = 2 kHz | >2x margin over 1.6 kHz requirement; leaves 4/8 kHz options open |
| IMU hires 20-bit FIFO (±16 g / ±2000 dps) | Maximum resolution for the NN input; 20-byte packets keep SPI traffic low |
| INT1 FIFO watermark (16 records) | Batch drain ≈ every 8 ms; GDMA bursts; ISR load negligible |
| Fusion output at 200 Hz | Above the 180 Hz target; satisfies the desktop UI's 200–400 Hz range |
| SD card on P4 for training data | User already soldered the SD slot; bandwidth (40 KB/s @ 2 kHz) trivial |
| SDIO 4-line SD interface | No SPI SD fallback — slot is 4-pin only |
| Two operating modes (dual / single) | Single mode bypasses NN + streams downsampled IMU raw for recording; CPU free for SD writes |
| IMU raw downsampled to 50 Hz on TCP | 2 kHz × 12 B would saturate Wi-Fi; 50 Hz × ~24 B = ~1.2 KB/s fits |
| Control channel: TCP NDJSON → C3 → SPI piggyback | No spare SPI peripheral on P4 (SPI1 is flash); control frames ride the existing status return |
| Sync marker (UUID) for cross-system alignment | No shared clock; both data streams carry the marker for post-hoc join |
| INA219 on C3 I2C GPIO8/9 (SDA/SCL) | Adafruit breakout at 0x40; measures P4+IMU rail; 1 Hz reported in status |
| Adafruit `setCalibration_32V_2A` defaults | 32 V range, /8 gain, R=0.1 Ω — physically unmodified breakout |
| 64-byte full-duplex SPI frames | Single frame size both directions; per-type CRC-16/CCITT; simple DMA-friendly protocol |
| JTAG header pins kept free | Zero-cost insurance; USB Serial/JTAG covers daily debugging anyway |
| Battery divider on C3 | C3 has free ADC pin (GPIO3/A3); offloads ADC duty from P4; telemetry rides existing SPI link |
| 100k + 200k divider | 2.8 V max output (safe for ADC), 14 µA drain, ~80% ADC range utilization |

---

## 9. Future Notes / Follow-ups

- [ ] Verify SPI2 (P4→C3) link at target speed with loopback test (hardware bench)
- [ ] Validate IMU FIFO drain scheduling under 2 kHz ODR (watch `missed_ticks`/overflow flags in P4 logs)
- [ ] Calibrate C3 ADC reading against a multimeter at 3–5 battery levels
- [ ] Calibrate INA219 against a known-current load (verify 1 mA/LSB against a calibrated meter)
- [ ] Consider 4 kHz IMU ODR if fusion quality at 200 Hz is insufficient
- [ ] JTAG pins (IO2–IO5) may be repurposed if more GPIOs are needed later
- [ ] Real ping measurement on C3 (currently a placeholder); replace with an ICMP echo task to the desktop
- [ ] NN milestones: training pipeline → TFLite-Micro model → benchmark vs VQF
- [ ] SD-card alignment tool: pair GCode job with SD training data by `sync_marker`
- [ ] SD card wear / power-loss safety on the recorder (currently no journaling or atomic-rename)
- [ ] Decide whether the C3 should also persist raw frames to its own flash (for redundancy)
- [ ] Real-device validation of the IMU raw downsampler at 2 kHz ODR (timing budget under SPI load)
- [ ] Validate the control piggyback path end-to-end on real hardware (TCP → C3 → SPI → P4)
- [ ] Validate SDIO 4-line SD init against the actual card variant in use
- [ ] Battery / INA219 long-run drift characterization (calibration over temperature)
- [ ] Final hardware bring-up pass with the assembled board + IMU + INA219 + SD card
