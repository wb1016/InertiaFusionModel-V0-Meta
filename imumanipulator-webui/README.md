# IMUManipulator Web UI

Desktop control software for the 3-axis IMU manipulator in
[`../imumanipulator`](../imumanipulator/): generates benchmark GCode jobs,
executes them on the firmware over USB CDC, shows live motion plots, and
renders dual-algorithm IMU fusion streamed over TCP (e.g. from the
[`../fusionhost`](../fusionhost/) ESP32-P4 system).

## Quick start

```bash
cd imumanipulator-webui
uv venv -p 3.14                 # first time only
source .venv/bin/activate
uv pip install -r requirements.txt
python -m server.app
```

Open **http://localhost:8080** (or `http://<desktop-ip>:8080` from the LAN).
The backend binds `0.0.0.0:8080` and is the only process that touches
hardware (serial + TCP); the browser is a build-free static UI.

**Status.** All desktop-side features are implemented and covered by the
test suite (36/36 pytest + end-to-end smoke + chart regression).  The
single-fusion + SD recording path is wired end-to-end on the desktop;
the firmware side (P4 control handler, SD recorder, IMU downsample task,
C3 control piggyback + control channel) is implemented against the IDF
headers but awaits hardware bench verification — see
[`../FUSIONHOST_ARCHITECTURE.md`](../FUSIONHOST_ARCHITECTURE.md) §9 for
the full list of remaining follow-ups.

## Typical session

1. **Connection** → `Auto-discover` (or pick a port and `Connect`). The app
   handshakes with the firmware at 115200 baud: it sends `?` and accepts the
   port that answers with a `STATUS:` block (retrying every 300 ms to cover
   the DTR-induced reset).
2. **Generate GCode** — max speed (°/s), max accel (°/s²), max displacement
   (≤ ±90°), duration, pattern (**sine sweep** default, step sequence
   optional), frequency, seed → the job is written to `jobs/`, validated and
   auto-loaded; the preview shows the planned profile.
3. **Level & Zero** — level the device with the mechanical jig, press
   `Enable & Zero`: the app sends `M0 E; M2 E`, waits for the ENABLED events,
   then `Z*` and confirms all three axes zeroed.
4. **Job** — drop any `.gcode` on the drop zone, pick it from the file list,
   or use the generated one (already loaded).
5. **Start** — the executor streams the job with a bounded send window
   (default 8 of the firmware's 32 queue slots — the firmware has **no flow
   control**, so pacing is host-side), reconciles positions against the
   firmware's `Final positions:` reports after every group move, and disables
   the motors when the job completes.
6. **Log + charts** — timestamped execution log (color-coded) and
   commanded accel/speed/displacement charts over a 15 s rolling window.
7. **IMU** — enter the ESP32's IP (or `IMU auto-connect`) for the dual
   fusion plots at the rate the device advertises (200–400 Hz acceptable).

No emergency stop in software by design — the device's circuit breaker is the
hard stop. A graceful *Stop* (finish the current move, feed nothing new) is
available.

## Firmware serial protocol (implemented by `../imumanipulator`)

115200 baud, line-based, case-insensitive; `;` separates commands on one
line. All moves are **relative signed steps**; commands queue in a 32-slot
buffer executed sequentially.

```
M<n> E / D                  enable / disable motor n (0,1,2)
M<n> S<steps> [A<accel>] [V<max>]    single-axis move (steps/s, steps/s²)
G X<st> [Y<st>] [Z<st>] [A<accel>] [V<max>]    multi-axis group move
Z* / Z0..Z2                 zero position counters (rejected while moving)
?                           status report
;                           command separator
```

Output lines are prefixed `[HH:MM:SS.mmm]`; key events: `EXEC:`,
`START M<n>`, `DONE M<n>`, `GROUP-START mask=0x…`, `GROUP-DONE`,
`Final positions: M0=… M1=… M2=…`, `ERROR: …`, `STATUS:` block, boot banner
`IMUManipulator v2.0`. M0/M1 share one enable pin (Ender-3 board).

## IMU mode + recording (FusionHost)

The IMU panel has two operating modes (the IMU firmware decides which to
serve; the desktop just toggles a flag):

- **Dual fusion** (default) — VQF + the NN slot. 200 Hz output, only the
  two quaternions streamed.
- **Single fusion + record** — VQF only. 200 Hz fusion + 50 Hz IMU raw
  (accel, gyro, temp, VQF quat) on the network; the FusionHost SD card
  saves the full 2 kHz stream with metadata.

Mode is selected via `IMU Mode & Recording → Apply mode`. Recording
start/stop is a separate button that generates a UUID sync marker and sends
it with the start command — the marker is also embedded in the
`@sync_marker=<UUID>` header of any generated GCode job, so the manipulator
GCode stream and the SD training data file can be aligned offline.

Battery voltage (LiPo divider), INA219 readings (P4 + IMU rail V/I/P),
ping RTT, current mode, and recording state are shown in the header
**gauges** (numeric only — no chart).

## Configuration (`config.json`)

| Key | Default | Meaning |
|---|---|---|
| `steps_per_degree` | 8.8889 | 200 steps/rev × 16 µsteps ÷ 360° (no gearing) |
| `limit_deg` | 90 | mechanical travel per axis (firmware allows 180 — app enforces 90) |
| `window` | 8 | executor send window (firmware queue: 32) |
| `watchdog` | 1.5× + 3 s | completion timeout factor/margin |
| `imu.port` / `hosts` | 8888 / [] | TCP server port + auto-connect candidates |
| `server.host/port` | 0.0.0.0:8080 | web UI bind |

## Tests

```bash
python -m pytest tests/           # parser, kinematics, executor, API
python tests/smoke_e2e.py         # zero → generate → run → IMU handshake
node tests/chart_repro.js         # chart rendering regression (node)
```

## Layout

```
imumanipulator-webui/
├── config.json            defaults (kinematics, limits, ports, watchdog)
├── server/                FastAPI backend
│   ├── app.py             REST + WebSocket endpoints, zero workflow, state
│   ├── fwproto.py         firmware line parser + command builders
│   ├── gencode.py         GCode dialect, trapezoid kinematics, simulation
│   ├── serial_link.py     USB CDC link + handshake auto-discovery
│   ├── executor.py        windowed streaming, position shadow, watchdog,
│   │                      commanded-profile telemetry
│   ├── imu_tcp.py         ESP32 TCP client, hello handshake, quat→Euler
│   └── hub.py             WebSocket broadcast hub
├── web/                   static UI (vanilla JS, no build step)
│   ├── index.html / app.js / style.css
│   └── charts.js          dependency-free canvas charts (15 s window)
├── tools/imu_mock.py      synthetic IMU TCP server (300 Hz) for development
├── jobs/                  generated .gcode files (persistent)
└── tests/                 pytest suite, e2e smoke, chart regression
```

## Notes

- Plots show the **commanded** profile (host-side trapezoid reconstruction) —
  the firmware emits no realtime telemetry.
- Generated jobs are absolute degrees relative to the zero pose; the executor
  converts to firmware-relative steps and enforces ±90° per axis.
- Set `MAX_ANGLE_DEG 90` in the firmware sketch so the device-side soft limit
  matches the mechanics.
- If the serial link drops mid-run, the device may still be draining its
  queued moves — the UI says so; the circuit breaker is the backstop.
