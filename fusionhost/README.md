# FusionHost — ESP32-P4 Sensor Fusion System

Neural-network orientation fusion on the **ESP32-P4**, with **VQF** (the
SlimeVR fusion algorithm, MIT) running side-by-side as the live comparison
target. The **ESP32-C3** is the SPI-slave Wi-Fi modem + LiPo battery monitor.
Output: **200 Hz** orientation stream over TCP (port 8888, NDJSON) for the
[`../imumanipulator-webui`](../imumanipulator-webui) desktop app.

Hardware design: [`../FUSIONHOST_ARCHITECTURE.md`](../FUSIONHOST_ARCHITECTURE.md)

## System overview

```
LiPo 3.7 V ──divider──▶ ESP32-C3 (SPI slave, Wi-Fi, battery ADC)
                           ▲
   ICM-42688-P ──SPI3──▶ ESP32-P4 ──SPI2──┘
   (2 kHz FIFO, INT1)      │ 200 Hz fusion (VQF + NN)
                           └─▶ TCP :8888 → imumanipulator-webui
```

Two independent SPI buses (GP-SPI3 → IMU, GP-SPI2 → C3) keep the 2 kHz IMU
stream free of modem contention. All SPI signals route through the **GPIO
Matrix** (the SPI2 IO-MUX pins GPIO7/8 are not broken out on the
WT9932P4-TINY board) — no PIO is involved; the P4's SPI controllers + GDMA
handle everything.

| Signal | P4 GPIO | Peer |
|---|---|---|
| SPI3 CLK/MOSI/MISO/CS | IO16/17/18/19 | ICM-42688-P pins 13/14/1/12 |
| IMU INT1 | IO20 | IMU pin 4 |
| SPI2 CLK/MOSI/MISO/CS | IO15/14/13/12 | C3 GPIO6/7/2/10 |
| Battery divider | — | C3 GPIO3 (A3) |

IMU config: gyro ±2000 dps + accel ±16 g at **2 kHz low-noise**, hires
20-byte FIFO packets, INT1 fires at a 16-record watermark.

## Status

| Milestone | State |
|---|---|
| 1. Bring-up: IMU driver, P4↔C3 SPI link, battery ADC, INA219, C3 TCP server | ✅ implemented |
| 2. VQF port at 200 Hz, streamed live as `fus.A` | ✅ implemented |
| 2b. SD recording + single-fusion mode + INA219 + sync marker + IMU-raw stream | ✅ implemented |
| 3. Training pipeline (synthetic data + QAT → int8 TFLite) | ⬜ next |
| 4. TFLite-Micro on P4, NN live as `fus.B` | ⬜ |
| 5. Candidates B/C + architecture sweep | � |
| 6. Benchmark campaign vs VQF | ⬜ |

The NN slot is currently an **identity stub**
(`p4-firmware/components/fusion/nn_model_stub.c`) behind the `nn_model_t`
interface; the TFLM model plugs in without touching the fusion engine.

## Operating modes

| Mode | What runs | Network stream | SD recording |
|---|---|---|---|
| **Dual fusion** (default) | VQF + NN slot (stub today) at 200 Hz | 200 Hz fusion, A=VQF, B=NN | off |
| **Single fusion + record** | VQF only at 200 Hz, IMU raw downsampled to 50 Hz | 200 Hz fusion + 50 Hz raw IMU | **on** (every 2 kHz sample, including VQF quat) |

Mode is selected via the web UI's "IMU Mode & Recording" panel; the choice is
sent to the C3 over TCP and forwarded to the P4 over the SPI status
piggyback.  Recording start/stop is a separate control message carrying a
sync marker UUID.

## Cross-system sync

The manipulator GCode job and the P4 training data file have **no shared
clock**.  Post-hoc alignment uses the **sync marker UUID**: every generated
job carries a `; @sync_marker=<UUID>` header line, and pressing
**Start recording** in the UI sends the same marker to the P4 — both data
streams record it.  An offline aligner joins by matching the marker.

The desktop intentionally does **not** try to start both at the same
millisecond (variable network/USB latency makes that impossible); instead it
fires the GCode job and the recording control in quick succession, and the
marker timestamps immediately after each marker are the true "zero" of that
run.

## Neural-network plan (milestones 3–6)

**Constraints** (verified against the ESP32-P4 datasheet and the
esp-nn/esp-tflite-micro checkouts): the P4's "PPA" is a pixel-processing
unit, **not** an NN engine — inference runs on the dual-core 400 MHz RISC-V
via ESP-NN **int8 SIMD kernels** (conv 1×1 ~4 ticks/MAC, FC ~1 tick/MAC).
At 200 Hz there are ~2M cycles/inference, so models must stay under
**~0.5M MACs, int8**, prefer 1×1 convs + FC. TFLite-Micro has no
accelerated recurrent ops → CNN/MLP only. Weights + tensor arena live in
internal HP L2MEM (768 KB).

**Input framing:** sliding window of 40 samples (0.2 s @ 200 Hz) × 6 axes,
stride 10 samples → 200 Hz output. Output is a **6D rotation** (two
orthonormal columns, Zhou et al.) — trains far better than quaternions;
firmware orthonormalizes (Gram-Schmidt) → quaternion for the wire.

| Candidate | Ops | MACs | Idea |
|---|---|---|---|
| A. Pure MLP | FC 240→96→64→6 | ~29K | sanity baseline, all-FC |
| B. Temporal CNN | depthwise [1,5] + 1×1 pointwise, stride 2 | ~100K | pure black box |
| C. Hybrid (primary) | strapdown integration + FC 62→64→64→6 | ~12K | NN learns only the drift correction, mirroring VQF's structure |

Plan: implement all three; **C is expected to win** (smallest model, lowest
latency, residual-learning problem).

**Training:** synthetic trajectories (smooth walks, sine sweeps, static
holds, motion bursts) rendered with the ICM-42688-P noise model (2.8
mdps/√Hz gyro, 65 µg/√Hz accel, ±0.5 dps ZRO + drift) → exact ground truth;
fine-tune on real logs from the 3-axis manipulator; QAT → int8 TFLite
(`representative_dataset`, per-layer quant error < 1% before flash);
train/synth splits by trajectory family to avoid leakage.

**Benchmark protocol** (manipulator + web UI, `fus.A`=VQF vs `fus.B`=NN):
static hold 60 s (drift), sine sweeps 0.1/0.5/1/2 Hz at ±30/60° (frequency
response), multi-axis Lissajous, random walk within ±90°, aggressive steps
(latency). Metrics: RMSE orientation error (deg), static drift (deg/min),
step-response latency, convergence time; plus runtime stats (inf µs,
missed ticks, FIFO overflows). The web UI already plots both fusions
overlaid — no UI changes needed.

## Repo layout

```
fusionhost/
├── shared/fusion_link_proto.h     64-byte full-duplex SPI frames (CRC-16)
├── p4-firmware/                   ESP-IDF project — target esp32p4
│   └── components/
│       ├── imu42688/              ICM-42688-P SPI/FIFO driver (2 kHz)
│       ├── vqf/                   VQF library (MIT, SlimeVR fork)
│       ├── fusion/                2 kHz ring → 200 Hz VQF(+NN) pipeline
│       ├── sd_recorder/           SDIO SD card CSV writer (training data)
│       ├── control/               control frames from C3 + 50 Hz downsample
│       └── fusion_link/           SPI2 master link to the C3
└── c3-firmware/                   ESP-IDF project — target esp32c3
    └── components/
        ├── spi_link/              SPI2 slave, CRC/magic validation
        ├── battery/               LiPo ADC (GPIO3, 100k/200k divider)
        ├── ina219/                INA219 driver (GPIO8/9 I2C, 0x40)
        └── tcp_fusion/            TCP :8888 NDJSON stream + hello frame
                                   + control-channel parser
    ```

## Build & flash

Both projects target **ESP-IDF 6.2** (checkout at `../include/esp-idf`):

```bash
export IDF_PATH="$PWD/../include/esp-idf"
source "$IDF_PATH/export.sh"
```

### P4 firmware

```bash
cd p4-firmware
idf.py set-target esp32p4
idf.py build
idf.py -p <HUSB-port> flash monitor    # USB Serial/JTAG on the HUSB Type-C
```

### C3 firmware

```bash
cd c3-firmware
idf.py set-target esp32c3
idf.py menuconfig        # FusionHost C3 → Wi-Fi SSID/password
idf.py build
idf.py -p <C3-port> flash monitor
```

## Wire protocol (shared/fusion_link_proto.h)

Full-duplex **64-byte** transactions: the P4 master pushes a payload of one
of three types and the C3 simultaneously returns its status frame (with
INA219 readings, ping RTT, and an optional piggybacked control payload).
Each payload carries its own length, so the per-direction CRC is computed
only over the used bytes.

| Type | Direction | Payload |
|---|---|---|
| `FL_TYPE_FUSION`     | P4→C3 | timestamp, `quat_a`=VQF, `quat_b`=NN, `inf_us`, flags (A/B valid, rest, FIFO overflow, mode, recording) |
| `FL_TYPE_IMU_RAW`    | P4→C3 | timestamp, raw accel (20-bit), raw gyro (20-bit), temp (0.01 °C), VQF quat |
| `FL_TYPE_CONTROL`    | P4→C3 | control subcommand + sync marker UUID (C3→P4 piggyback carries the same) |
| status               | C3→P4 | battery mV, INA219 V/I/P, Wi-Fi state, TCP clients, heap, ping ms, optional control payload |

## TCP contract (C3 → desktop)

- Port **8888**; hello on connect:
  `{"hello":"imu-esp32c3","fw":"fusionhost-c3","rate_hz":200}`
- NDJSON at 200 Hz (dual mode) or 200 Hz fusion + 50 Hz IMU raw (single mode):
  fusion: `{"t_ms":…,"fus":{"A":{"q":[w,x,y,z]},"B":{"q":[…]}},"diag":{"inf_us":…,"flags":…,"bat_mv":…,"ina_v_mv":…,"ina_i_ua":…,"ina_p_mw":…,"ping_ms":…,"mode":"dual|single","recording":true|false}}`
  imu_raw: `{"t_us":…,"imu_raw":{"a":[…],"g":[…],"temp_cdeg":…},"fus":{"A":{"q":[…]}}}`
- Up to 4 concurrent clients; non-blocking sends, slow clients drop frames.
- **Control channel** (NDJSON, sent by the desktop to any connected
  client socket — forwarded to the P4 via the next SPI status piggyback):
  - `{"type":"control","action":"mode_dual"|"mode_single"}` — switch
  - `{"type":"control","action":"rec_start","marker":"<UUID>"}` — start SD
    recording with sync marker
  - `{"type":"control","action":"rec_stop"}` — stop SD recording

## Bring-up checklist

> Hardware bring-up is documented as follow-ups in
> [`FUSIONHOST_ARCHITECTURE.md`](../FUSIONHOST_ARCHITECTURE.md).  Once the
> assembled board + IMU + INA219 + SD card is on the bench, the planned
> sequence is: SPI loopback test → FIFO drain under 2 kHz ODR → control
> piggyback path end-to-end → INA219 calibration check → single-mode SD
> recording → full 60 s drift / sine-sweep / Lissajous / step benchmark.

## Notes & decisions

- **Hires FIFO scaling:** accel/gyro assembled as sign-extended 20-bit with
  LSB = 16 g / 2¹⁹ and 2000 dps / 2¹⁹ (datasheet §6.1 Packet 4). The SlimeVR
  nRF driver's accel constant appears 16× off — harmless there because VQF
  normalizes accel; this firmware uses the mathematically correct value.
- **VQF parameters** = SlimeVR `DefaultVQFParams` (tauAcc 2.0 s, rest
  2.0 s / 0.6 °/s / 0.06 m/s²), fed at 2 kHz (gyro + accel both).
- **200 Hz output** (user-confirmed): fusion tick 5 ms on core 0, SPI push
  on core 1; FreeRTOS tick 1 kHz in both projects.
- **No PSRAM needed** — ring buffers and VQF state fit in the P4's 768 KB
  HP L2MEM; the KB-scale int8 NN models will also live in internal RAM.
- `CONFIG_PARTITION_TABLE_OFFSET=0xc000` on the P4 (bootloader size
  workaround used by Espressif's own TFLM examples).
- SDK config for Wi-Fi lives in the C3 Kconfig (`FUSIONHOST_WIFI_SSID` /
  `FUSIONHOST_WIFI_PASSWORD`).

## SD card (P4)

- **Wiring:** SDIO 4-line on the user-soldered slot — IO39–IO48, do not
  repurpose any of these pins.
- **Filesystem:** `CONFIG_FATFS_EXFAT=y` is set in `sdkconfig.defaults`;
  this is required for any **SDXC card >32 GB** (which ships as exFAT).
  Cards ≤32 GB (FAT32) also work. Without `CONFIG_FATFS_EXFAT=y`, the
  mount fails with `FR_NO_FILESYSTEM`.
- **Throughput:** at 2 kHz with one CSV line per sample (~50 bytes), the
  recorder writes ~40 KB/s sustained — well below the U1 Class 10 minimum
  (10 MB/s sequential). A 128 GB card holds ~900 hours of recording.
- **Power-loss safety:** the recorder appends to the open file and only
  closes on the stop command. **Always stop recording via the UI before
  cutting power** to avoid corrupting the open file or the FAT/exFAT
  metadata. Journaling / atomic-rename per run is on the follow-ups
  list (see `FUSIONHOST_ARCHITECTURE.md` §9).
- **Format:** leave `format_if_mount_failed = false` in production. If
  you need to wipe the card, format it on a PC first.
