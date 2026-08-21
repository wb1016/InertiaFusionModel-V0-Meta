# IMUManipulator — Arduino Firmware

3-axis gyroscope manipulator controller for benchmarking 6-axis IMU sensors.

**Hardware:** Ender-3 Melzi v1.1.x board (ATmega1284P + MightyCore + urboot)
**Desktop control:** [`../imumanipulator-webui`](../imumanipulator-webui) —
GCode generation, execution, live plots, and IMU fusion display.

> **Mechanical travel is ±90° per axis** (6 directions). The firmware soft
> limit is `MAX_ANGLE_DEG 180` — set it to **90** (one-line change below) so
> the device-side limit matches the mechanics. The desktop app enforces ±90°
> regardless.

## Pin Mapping

| Motor       | Step Pin  | Dir Pin   | Enable Pin    |
|-------------|-----------|-----------|---------------|
| 0 (X-axis)  | PD7 (D15) | PC5 (D21) | PD6 (D14)     |
| 1 (Y-axis)  | PC6 (D22) | PC7 (D23) | PD6 (D14) ⚠️  |
| 2 (Z-axis)  | PB3 (D3)  | PB2 (D2)  | PA5 (D26)     |

> ⚠️ Motors 0 and 1 share the same enable pin (PD6). Enabling/disabling one
> affects both drivers. This is a hardware limitation of the Ender-3 board.

| Function     | Pin       | Notes                              |
|--------------|-----------|------------------------------------|
| E-Stop btn   | PD2 (D10) | INT0, internal pullup, active-low  |

Microstepping is fixed at **16×** by PCB wiring (cannot be changed in
software).

## Serial Protocol (115200 baud)

All commands are **case-insensitive** and **whitespace-tolerant**.
Multiple commands on one line are separated by `;` and queue in a 32-slot
circular buffer, executed strictly sequentially.

### Motor Enable / Disable

```
M0 E          Enable motor 0  (also clears emergency stop)
M0 D          Disable motor 0 (driver goes high-impedance)
M1 E          Enable motor 1
M1 D          Disable motor 1
M2 E          Enable motor 2
M2 D          Disable motor 2
```

### Single-Axis Move

```
M<n> S<steps> [A<accel>] [V<max_speed>]

  M<n>      Motor index (0, 1, 2)
  S<steps>  Signed step count (+CW).  Must be non-zero.
  A<accel>  Acceleration in steps/s²    (default: 800,  min: 10)
  V<max>    Maximum speed in steps/s    (default: 1500, min: 10)
```

Examples:
```
M0 S1600 A500            Move X-axis +1600 steps (~180°), accel 500
M1 S-800 A1000 V2000     Move Y-axis -800 steps, accel 1000, max 2000
```

DONE is reported immediately when the single axis finishes.

### Group (Multi-Axis) Move

```
G X<steps> [Y<steps>] [Z<steps>] [A<accel>] [V<max_speed>]

All specified axes start simultaneously with the same accel/max-speed
parameters.  At least one axis must be given.  Each axis follows its own
independent trapezoidal ramp.

DONE is reported only after ALL axes finish, with a final position summary.
```

Examples:
```
G X1000 Y500 Z-200 A800 V1500    3-axis synchronized move
G X800 Y800                       2-axis move (X+Y), Z stays still
G Z-444                           1-axis via G (works, but prefer M2)
```

> Moves are **relative step counts** — the firmware computes
> `target = current_position + steps`. Absolute positions are only reported
> in the log output (see below).

### Zero Position

```
Z0           Reset motor 0 position counter to 0°
Z1           Reset motor 1 position counter to 0°
Z2           Reset motor 2 position counter to 0°
Z*           Reset all three at once
```

Use this after manually aligning the manipulator to its home position
(e.g. with a physical jig or IMU level reading).  Rejected while any
motor is moving.

### Emergency Stop

```
!                         Instant stop — hardware interrupt or serial
```

(Not exposed in the desktop UI — the device's circuit breaker is the
primary safety mechanism.)

### Status Query

```
?                         Print all motor states, queue depth, e-stop flag
```

This is the handshake command the desktop app uses for auto-discovery: a
valid `STATUS:` reply block proves the port is the manipulator.

### Chaining / Queueing

Commands are queued in a **32-slot circular buffer** and executed
sequentially.  A command (single or group) must fully complete before
the next is dequeued. There is **no ack/flow control** — a full queue drops
commands (`ERROR: command queue full — command dropped`), so hosts must pace
sending (the desktop app uses a window of 8 and tracks `GROUP-DONE`).

```
M0 S800; M1 S400; M2 S200 A100      3 queued single-axis moves
G X1600 Y800 A500                   1 group move
Z*                                   zero all (after above finishes)
```

## Angular Limits

Each motor is limited to **±180°** from its home (power-on / zeroed) position
in the default build. **For this manipulator set `MAX_ANGLE_DEG` to 90:**

```
#define MAX_ANGLE_DEG  90     // mechanical travel: ±90° per axis
```

The conversion is:
```
steps = degrees × STEPS_PER_DEGREE
```

Default `STEPS_PER_DEGREE = 8.8889` (200-step/rev motor × 16 µstep ÷ 360°,
no gearing) — verified correct for this device (1.8°/step motor, 16×
microstepping forced by PCB, no belts or gears). **Edit this value** in the
sketch if your manipulator uses belts, gears, or worm drives.

## Output Format

Every event is timestamped in `[HH:MM:SS.mmm]` (ms since boot):

```
[00:00:00.205] IMUManipulator v2.0 — 3-axis gyro manipulator
[00:00:00.205]   IDLE
[00:00:05.123] EXEC: G X800 Y-400 Z200 A600 V1200
[00:00:05.124]   Motor 0 ENABLED
[00:00:05.124]   START M0 steps=800  → pos=800 steps  (89.98°)
[00:00:05.125]   Motor 1 ENABLED
[00:00:05.125]   START M1 steps=-400  → pos=-400 steps  (-44.99°)
[00:00:05.126]   Motor 2 ENABLED
[00:00:05.126]   START M2 steps=200  → pos=200 steps  (22.50°)
[00:00:05.126]   GROUP-START  mask=0x7  accel=600  max=1200
[00:00:05.731]   DONE  M2  pos=200 steps  (22.50°)
[00:00:06.150]   DONE  M1  pos=-400 steps  (-44.99°)
[00:00:06.612]   DONE  M0  pos=800 steps  (89.98°)
[00:00:06.612]   GROUP-DONE  (all axes)
[00:00:06.612]   Final positions:  M0=800 steps  (89.98°)  M1=-400 steps  (-44.99°)  M2=200 steps  (22.50°)
```

Host software uses `GROUP-START mask=…` / `GROUP-DONE` / `Final positions:`
for flow control and position reconciliation (see the executor in
`imumanipulator-webui`).

## Calibration

1. Set your `STEPS_PER_DEGREE`:
   ```
   STEPS_PER_DEGREE = (motor_steps_per_rev × microsteps × gear_ratio) / 360
   ```
2. Home the manipulator (physical jig, IMU level reading, etc.), then send `Z*`.
3. The ±180° (or ±90°) limit is enforced in software.  Endstop switches are
   **not used** (mechanically incompatible with a full 180° sweep).

## Integration with the Web UI

The desktop app (`../imumanipulator-webui`) speaks this protocol directly:
`?`-based auto-discovery, windowed `G …` streaming, `Z*` zeroing, and
`GROUP-DONE`-driven position reconciliation. No firmware changes required.

## Flashing

```bash
arduino-cli compile -b MightyCore:avr:1284p imumanipulator.ino
arduino-cli upload -b MightyCore:avr:1284p -p /dev/ttyUSB0 imumanipulator.ino
```
