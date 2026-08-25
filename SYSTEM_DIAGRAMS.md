# System Block Diagram & Workflow

Mermaid diagrams of the whole InertiaFusionModel system: the FusionHost
head sensor (ESP32-P4 + ESP32-C3), the imumanipulator (ATMega1284P motion
rig), and the imumanipulator-webui desktop app.

## 1. System block diagram

```mermaid
flowchart TD
    subgraph FH["FusionHost — head sensor"]
        BAT["LiPo 3.7 V battery"]
        INA["INA219 shunt monitor · I2C addr 0x40"]
        DIV["resistor divider"]
        IMU["ICM-42688-P · 6-axis IMU · 2 kHz FIFO"]
        P4["ESP32-P4 · fusion host · SPI2 + SPI3 + SDIO master"]
        C3["ESP32-C3 · Wi-Fi modem · SPI2 slave · I2C master"]
        SD["SD card · SDIO 4-line · training data"]
        BAT -->|"VIN"| INA
        INA -->|"VOUT · powers P4"| P4
        INA -->|"VOUT · powers IMU"| IMU
        BAT -->|"3.7 V"| DIV
        DIV -->|"GPIO3 = ADC1_CH3"| C3
        P4 -->|"SPI3 24 MHz · GPIO 16/17/18/19"| IMU
        IMU -->|"INT1 data-ready · GPIO20"| P4
        P4 -->|"SPI2 40 MHz · 64-byte full-duplex frames · GPIO 15/14/13/12"| C3
        C3 -->|"I2C 100 kHz · GPIO 8/9"| INA
        P4 -->|"SDIO 4-line"| SD
    end

    subgraph PC["imumanipulator-webui — desktop PC"]
        WEB["web/ SPA · charts · job UI"]
        API["app.py · FastAPI REST + /ws"]
        HUB["hub.py · WebSocket broadcast hub"]
        GEN["gencode.py · job generator + bounds validator"]
        EXEC["executor.py · windowed job runner · watchdog · telemetry"]
        FWP["fwproto.py · G4 wire format + limits"]
        SER["serial_link.py · USB CDC auto-discover"]
        IMUC["imu_tcp.py · IMU TCP client · quat to euler"]
        CFG["config.json · limits · generator params"]
        WEB <-->|"/ws · charts + status"| HUB
        API --> GEN
        API --> EXEC
        API --> SER
        API --> IMUC
        API --> CFG
        GEN --> EXEC
        EXEC --> FWP
        FWP --> SER
        EXEC -->|"25 Hz telemetry + position"| HUB
        IMUC -->|"200 Hz euler + diag"| HUB
    end

    subgraph MANIP["imumanipulator — ATMega1284P · MightyCore"]
        G4["G4 continuous engine · window queue 32"]
        DRV["stepper driver · STEP + DIR"]
        MOT["motor axes · ±90° · 8.8889 steps/deg"]
        G4 --> DRV
        DRV --> MOT
    end

    RTR["OpenWrt router · Wi-Fi 4/6 AP"]

    C3 <-->|"Wi-Fi 2.4 GHz · station"| RTR
    RTR <-->|"TCP :8888 · NDJSON 200 Hz + control messages"| IMUC
    SER <-->|"USB CDC · 115200 baud · G4 commands"| G4
```

Wire-direction notes:

- `P4 → C3` SPI frames carry fusion quaternions, IMU-raw downsamples and
  control messages; the C3's reply frame in the same transaction carries
  status (battery, INA219, Wi-Fi, TCP clients, heap).
- `webui → C3` control messages (record start/stop, single/dual mode) travel
  back over the same TCP connection and are piggybacked to the P4 on SPI.
- The INA219 sits **in series** with the IMU power rail — removing it cuts
  IMU power (see troubleshooting history).

## 2. Work flowchart

```mermaid
flowchart TD
    START["start webui · python -m server.app"] --> BOOT["start_background · serial auto-discover + IMU auto-connect"]
    BOOT --> HS{"IMU answers hello on TCP :8888?"}
    HS -- "no · retry" --> HS
    HS -- "yes" --> RUN["streaming state · hello imu-esp32c3 · rate_hz 200"]

    subgraph SENSE["Sensing path · IMU to charts"]
        I1["ICM-42688-P FIFO fills · 2 kHz · INT1"] --> I2["P4 imu_task drains FIFO to ring buffer"]
        I2 --> I3["fusion_task 200 Hz · VQF quat A · NN quat B"]
        I3 --> I4["SPI2 64-byte frame to C3 slave"]
        I4 --> I5["C3 TCP server :8888 · NDJSON stream"]
        I5 --> I6["imu_tcp.py parses · quat to euler"]
        I6 --> I7["hub.py to /ws · browser charts"]
    end

    subgraph CTRL["Control + recording path"]
        K1["UI button → POST /api/imu/control"] --> K2["imu_tcp.py sends control JSON over TCP"]
        K2 --> K3["C3 queues control for next SPI transaction"]
        K3 --> K4["P4 control handler · SD recorder start/stop + mode"]
    end

    subgraph MOVE["Motion path · job to motor"]
        J1["UI params → POST /api/generate"] --> J2["gencode.py builds continuous segments"]
        J2 --> J3{"_validate_cont_bounds · within ±60 deg and limits?"}
        J3 -- "no · 400 refuse job" --> J1
        J3 -- "yes" --> J4[".gcode saved under jobs/"]
        J4 --> J5["POST /api/job/start → executor.py"]
        J5 --> J6["windowed pacing · issued/confirmed shadows · watchdog"]
        J6 --> J7["fwproto.py encodes G4 → serial_link · USB CDC 115200"]
        J7 --> J8["AVR G4 engine · queue 32 · contStep sets STEP + DIR"]
        J8 --> J9["motor moves · signed direction · ±90 deg bounded"]
        J9 --> J10["telemetry + position → executor → hub → charts"]
    end

    RUN --> SENSE
    RUN --> CTRL
    RUN --> MOVE
```

Failure behaviors baked into the flowchart:

- Generator refuses to emit any job whose integer-step path would exceed
  `max_disp_deg` — a bad job never reaches the motor.
- Executor watchdog (factor × expected duration + margin) stops the job if
  telemetry stalls.
- C3-side INA219 and battery are telemetry only: missing hardware logs a
  warning and retries instead of aborting. P4-side IMU is mandatory (it
  aborts on `WHO_AM_I` mismatch).

## 3. Key numbers

| Item | Value |
|---|---|
| IMU | ICM-42688-P, 2 kHz FIFO, 20-byte hires packets |
| Fusion | 200 Hz on ESP32-P4 (VQF + NN, quat A/B) |
| P4→C3 SPI | 40 MHz, 64-byte full-duplex frames, GPIO 15/14/13/12 ↔ 6/7/2/10 |
| IMU SPI | 24 MHz mode 0, GPIO 16/17/18/19, INT1 GPIO20 |
| C3 TCP | port 8888, newline-delimited JSON |
| Hello frame | `{"hello":"imu-esp32c3","fw":"fusionhost-c3","rate_hz":200}` |
| Webui server | `0.0.0.0:8080`, WebSocket at `/ws` |
| Serial link | USB CDC, 115200 baud |
| Steps per degree | 8.8889 (1.8° motor, 16× microstep) |
| Travel | ±90° = 800 steps from home |
| Generator defaults | 45 °/s, 22 °/s², ±60°, 60 s, 10 Hz segments, seed 6767 |
| Firmware ceilings | 6666 steps/s, accel 10–1,000,000 steps/s² |
