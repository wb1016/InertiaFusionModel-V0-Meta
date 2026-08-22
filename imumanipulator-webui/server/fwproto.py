"""Firmware serial protocol — line parser and command builder.

Mirrors `../imumanipulator/imumanipulator.ino` (v2.0).  Every firmware line is
prefixed with a `[HH:MM:SS.mmm]` timestamp (ms since boot).  The parser turns
raw lines into typed event dicts; the builders produce the command lines the
firmware accepts (all relative-step, case-insensitive).

Event types:
  banner, idle, exec, motor_enabled, motor_disabled, motor_zeroed,
  start, done, group_start, group_done, final_positions,
  status_begin, motor_state, queue_state, estop_state,
  estop, estop_cleared, error, other
"""

from __future__ import annotations

import re
from typing import Any

TS_RE = re.compile(r"^\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\]\s?(.*)$")

# Payload patterns (matched against the timestamp-stripped, whitespace-stripped text).
P_BANNER = re.compile(r"^IMUManipulator")
P_IDLE = re.compile(r"^IDLE$")
P_EXEC = re.compile(r"^EXEC:\s*(.*)$")
P_MOTOR_EN_DIS = re.compile(r"^Motor\s+(\d)\s+(ENABLED|DISABLED)$")
P_MOTOR_ZEROED = re.compile(r"^Motor\s+(\d)\s+zeroed\s+\(was\s+(-?\d+)\s+steps,\s+(-?[\d.]+)deg\)$")
P_START = re.compile(r"^START\s+M(\d)\s+steps=(-?\d+)\s+->\s+pos=(-?\d+)\s+steps\s+\((-?[\d.]+)deg\)$")
P_GROUP_START = re.compile(r"^GROUP-START\s+mask=0x([0-9A-Fa-f]+)\s+accel=(\d+)\s+max=(\d+)$")
P_DONE = re.compile(r"^DONE\s+M(\d)\s+pos=(-?\d+)\s+steps\s+\((-?[\d.]+)deg\)$")
P_GROUP_DONE = re.compile(r"^GROUP-DONE")
P_FINAL = re.compile(r"^Final positions:\s*(.*)$")
P_FINAL_POS = re.compile(r"M(\d)=(-?\d+)\s+steps\s+\((-?[\d.]+)deg\)")
P_STATUS = re.compile(r"^STATUS:$")
P_MOTOR_STATE = re.compile(r"^M(\d):\s+en=([01])\s+pos=(-?\d+)\s+steps\s+\((-?[\d.]+)deg\)\s+moving=([YN])$")
P_QUEUE = re.compile(r"^Queue:\s+(\d+)/(\d+)$")
P_ESTOP_STATE = re.compile(r"^E-stop:\s+(clear|ACTIVE)$")
P_ESTOP = re.compile(r"^EMERGENCY STOP")
P_ESTOP_CLEARED = re.compile(r"^E-stop cleared by motor enable$")
P_ERROR = re.compile(r"^ERROR:\s*(.*)$")

#: Firmware speed ceiling: 1e6 µs/s ÷ MIN_STEP_DELAY_US (150 µs).
FIRMWARE_MAX_SPEED_STEPS_S = 6666
FIRMWARE_MIN_ACCEL = 10
FIRMWARE_MIN_SPEED = 10


def parse_ts(txt: str) -> int | None:
    """Parse the `[HH:MM:SS.mmm]` prefix into milliseconds, or None."""
    m = TS_RE.match(txt)
    if not m:
        return None
    h, mi, s, ms = (int(g) for g in m.groups()[:4])
    return ((h * 60 + mi) * 60 + s) * 1000 + ms


def parse_line(raw: str) -> dict[str, Any]:
    """Parse one raw serial line into a typed event dict."""
    m = TS_RE.match(raw)
    ts_ms = parse_ts(raw)
    payload = m.group(5).strip() if m else raw.strip()
    ev: dict[str, Any] = {"type": "other", "raw": raw, "ts_ms": ts_ms, "text": payload}

    if P_BANNER.match(payload):
        ev["type"] = "banner"
    elif P_IDLE.match(payload):
        ev["type"] = "idle"
    elif (g := P_EXEC.match(payload)):
        ev.update(type="exec", cmd=g.group(1))
    elif (g := P_MOTOR_EN_DIS.match(payload)):
        ev.update(type="motor_enabled" if g.group(2) == "ENABLED" else "motor_disabled",
                  motor=int(g.group(1)))
    elif (g := P_MOTOR_ZEROED.match(payload)):
        ev.update(type="motor_zeroed", motor=int(g.group(1)),
                  old_steps=int(g.group(2)), old_deg=float(g.group(3)))
    elif (g := P_START.match(payload)):
        ev.update(type="start", motor=int(g.group(1)), steps=int(g.group(2)),
                  pos_steps=int(g.group(3)), pos_deg=float(g.group(4)))
    elif (g := P_GROUP_START.match(payload)):
        ev.update(type="group_start", mask=int(g.group(1), 16),
                  accel=int(g.group(2)), max_speed=int(g.group(3)))
    elif (g := P_DONE.match(payload)):
        ev.update(type="done", motor=int(g.group(1)),
                  pos_steps=int(g.group(2)), pos_deg=float(g.group(3)))
    elif P_GROUP_DONE.match(payload):
        ev["type"] = "group_done"
    elif (g := P_FINAL.match(payload)):
        positions = [{"motor": int(m), "steps": int(s), "deg": float(d)}
                     for m, s, d in P_FINAL_POS.findall(g.group(1))]
        ev.update(type="final_positions", positions=positions)
    elif P_STATUS.match(payload):
        ev["type"] = "status_begin"
    elif (g := P_MOTOR_STATE.match(payload)):
        ev.update(type="motor_state", motor=int(g.group(1)), enabled=g.group(2) == "1",
                  pos_steps=int(g.group(3)), pos_deg=float(g.group(4)),
                  moving=g.group(5) == "Y")
    elif (g := P_QUEUE.match(payload)):
        ev.update(type="queue_state", count=int(g.group(1)), capacity=int(g.group(2)))
    elif (g := P_ESTOP_STATE.match(payload)):
        ev.update(type="estop_state", active=g.group(1) == "ACTIVE")
    elif P_ESTOP.match(payload):
        ev["type"] = "estop"
    elif P_ESTOP_CLEARED.match(payload):
        ev["type"] = "estop_cleared"
    elif (g := P_ERROR.match(payload)):
        ev.update(type="error", message=g.group(1))
    return ev


# ---------------------------------------------------------------------------
#  Command builders
# ---------------------------------------------------------------------------

def cmd_enable(motor: int) -> str:
    return f"M{motor} E"


def cmd_disable(motor: int) -> str:
    return f"M{motor} D"


def cmd_zero_all() -> str:
    return "Z*"


def cmd_status() -> str:
    return "?"


def cmd_group_move(dx: int, dy: int, dz: int, accel: int, max_speed: int) -> str:
    """Build a firmware group-move line from relative step deltas.

    Zero-delta axes are omitted (firmware tolerates, but shorter lines are
    safer against the 79-char limit).
    """
    parts = []
    if dx:
        parts.append(f"X{dx}")
    if dy:
        parts.append(f"Y{dy}")
    if dz:
        parts.append(f"Z{dz}")
    if not parts:
        raise ValueError("group move requires at least one axis")
    parts.append(f"A{accel}")
    parts.append(f"V{max_speed}")
    line = "G " + " ".join(parts)
    if len(line) > 79:
        raise ValueError(f"command too long ({len(line)} chars): {line}")
    return line


def cmd_arc_move(dx: int, dy: int, dz: int, ci: int, cj: int, ck: int,
                 accel: int, max_speed: int) -> str:
    """Build a firmware arc-move line (G2/G3 dialect)."""
    parts = ["G2"]
    for axis, d in (("X", dx), ("Y", dy), ("Z", dz)):
        if d:
            parts.append(f"{axis}{d}")
    for axis, c in (("I", ci), ("J", cj), ("K", ck)):
        if c:
            parts.append(f"{axis}{c}")
    parts.append(f"A{accel}")
    parts.append(f"V{max_speed}")
    line = " ".join(parts)
    if len(line) > 79:
        raise ValueError(f"command too long ({len(line)} chars): {line}")
    return line


def cmd_cont_move(ax: int, ay: int, az: int, vx: int, vy: int, vz: int,
                  dt: float) -> str:
    """Build a firmware continuous-accel line (G4 dialect).

    `ax/ay/az` are per-axis accel in steps/s^2; `vx/vy/vz` are the starting
    velocities in steps/s; `dt` is the segment duration in seconds.  The
    firmware integrates all axes continuously (no stop between segments).
    """
    parts = ["G4"]
    for axis, a in (("AX", ax), ("AY", ay), ("AZ", az)):
        parts.append(f"{axis}{a}")
    for axis, v in (("VX", vx), ("VY", vy), ("VZ", vz)):
        parts.append(f"{axis}{v}")
    parts.append(f"D{dt:.4f}")
    line = " ".join(parts)
    if len(line) > 79:
        raise ValueError(f"command too long ({len(line)} chars): {line}")
    return line
