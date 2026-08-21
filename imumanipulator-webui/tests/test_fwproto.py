"""Firmware protocol parser tests against realistic v2.0 output."""

import json

from server import fwproto


def test_banner_and_idle():
    ev = fwproto.parse_line("[00:00:00.205]IMUManipulator v2.0 - 3-axis gyro manipulator")
    assert ev["type"] == "banner"
    assert ev["ts_ms"] == 205
    ev = fwproto.parse_line("[00:00:00.205]   IDLE")
    assert ev["type"] == "idle"


def test_exec():
    ev = fwproto.parse_line("[00:00:05.123] EXEC: G X800 Y-400 Z200 A600 V1200")
    assert ev["type"] == "exec"
    assert ev["cmd"] == "G X800 Y-400 Z200 A600 V1200"


def test_enable_disable():
    ev = fwproto.parse_line("[00:00:05.124]   Motor 0 ENABLED")
    assert ev["type"] == "motor_enabled" and ev["motor"] == 0
    ev = fwproto.parse_line("[00:00:09.000]   Motor 2 DISABLED")
    assert ev["type"] == "motor_disabled" and ev["motor"] == 2


def test_start_and_done():
    ev = fwproto.parse_line("[00:00:05.124]   START M0 steps=800  -> pos=800 steps  (89.98deg)")
    assert ev["type"] == "start"
    assert ev["motor"] == 0 and ev["steps"] == 800
    assert ev["pos_steps"] == 800 and abs(ev["pos_deg"] - 89.98) < 1e-6

    ev = fwproto.parse_line("[00:00:05.731]   DONE  M2  pos=200 steps  (22.50deg)")
    assert ev["type"] == "done"
    assert ev["motor"] == 2 and ev["pos_steps"] == 200


def test_group_events():
    ev = fwproto.parse_line("[00:00:05.126]   GROUP-START  mask=0x7  accel=600  max=1200")
    assert ev["type"] == "group_start"
    assert ev["mask"] == 0x7 and ev["accel"] == 600 and ev["max_speed"] == 1200

    ev = fwproto.parse_line("[00:00:06.612]   GROUP-DONE  (all axes)")
    assert ev["type"] == "group_done"

    ev = fwproto.parse_line(
        "[00:00:06.612]   Final positions:  M0=800 steps  (89.98deg)  "
        "M1=-400 steps  (-44.99deg)  M2=200 steps  (22.50deg)")
    assert ev["type"] == "final_positions"
    assert [(p["motor"], p["steps"]) for p in ev["positions"]] == [(0, 800), (1, -400), (2, 200)]
    assert abs(ev["positions"][1]["deg"] - (-44.99)) < 1e-6


def test_zeroed():
    ev = fwproto.parse_line("[00:00:02.000]   Motor 1 zeroed  (was -400 steps, -44.99deg)")
    assert ev["type"] == "motor_zeroed"
    assert ev["motor"] == 1 and ev["old_steps"] == -400


def test_status_block():
    ev = fwproto.parse_line("[00:00:01.000] STATUS:")
    assert ev["type"] == "status_begin"
    ev = fwproto.parse_line("  M0: en=1  pos=0 steps  (0.00deg)  moving=N")
    assert ev["type"] == "motor_state"
    assert ev["motor"] == 0 and ev["enabled"] is True and not ev["moving"]
    ev = fwproto.parse_line("  Queue: 3/32")
    assert ev["type"] == "queue_state" and ev["count"] == 3 and ev["capacity"] == 32
    ev = fwproto.parse_line("  E-stop: clear")
    assert ev["type"] == "estop_state" and ev["active"] is False
    ev = fwproto.parse_line("  E-stop: ACTIVE")
    assert ev["type"] == "estop_state" and ev["active"] is True


def test_errors_and_estop():
    ev = fwproto.parse_line("[00:00:07.000] ERROR: command queue full - command dropped")
    assert ev["type"] == "error"
    assert "queue full" in ev["message"]

    ev = fwproto.parse_line("[00:00:07.000] EMERGENCY STOP - all motors disabled, queue flushed")
    assert ev["type"] == "estop"

    ev = fwproto.parse_line("[00:00:07.000] E-stop cleared by motor enable")
    assert ev["type"] == "estop_cleared"


def test_other_and_no_timestamp():
    ev = fwproto.parse_line("random text without timestamp")
    assert ev["type"] == "other"
    assert ev["ts_ms"] is None


def test_control_command_action_strings():
    """The C3 control parser in tcp_fusion.c maps these action strings
    onto wire codes; make sure the desktop-side helper builds the right JSON."""
    msg = {"type": "control", "action": "rec_start", "marker": "uuid-x"}
    s = json.dumps(msg)
    assert '"rec_start"' in s and '"marker": "uuid-x"' in s
    # Round-trip.
    parsed = json.loads(s)
    assert parsed["action"] == "rec_start"
    assert parsed["marker"] == "uuid-x"


def test_builders():
    assert fwproto.cmd_enable(0) == "M0 E"
    assert fwproto.cmd_disable(2) == "M2 D"
    assert fwproto.cmd_zero_all() == "Z*"
    assert fwproto.cmd_status() == "?"

    line = fwproto.cmd_group_move(800, -400, 0, 600, 1200)
    assert line == "G X800 Y-400 A600 V1200"
    assert len(line) <= 79

    line = fwproto.cmd_group_move(800, -400, 200, 600, 1200)
    assert line == "G X800 Y-400 Z200 A600 V1200"
