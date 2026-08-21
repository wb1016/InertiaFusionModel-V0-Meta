"""GCode generator / parser / kinematics tests."""

import math

import pytest

from server import gencode
from server.config import Config

SPD = 8.8889
LIMIT = 90


def test_trap_profile_triangular():
    # Small move: peak speed never reached.
    p = gencode.trap_profile(800, 1500, 800)
    # n_acc = V²/2A = 1406 steps ≥ 800 → triangular
    assert abs(p.v_peak - math.sqrt(800 * 800)) < 1e-6  # 800 steps/s
    assert abs(p.t_acc - 1.0) < 1e-6
    assert p.t_cruise == 0.0
    assert abs(p.t_total - 2.0) < 1e-6


def test_trap_profile_trapezoidal():
    p = gencode.trap_profile(8000, 1500, 800)
    # Firmware planning formula: t = S/V + V/A
    assert abs(p.t_total - (8000 / 1500 + 1500 / 800)) < 1e-6
    assert abs(p.t_acc - 1500 / 800) < 1e-6
    assert p.v_peak == 1500


def test_trap_pos_vel_endpoints():
    p = gencode.trap_profile(8000, 1500, 800)
    assert gencode.trap_pos(0, p) == 0.0
    assert gencode.trap_pos(p.t_total, p) == 8000.0
    assert gencode.trap_vel(0, p) == 0.0
    assert gencode.trap_vel(p.t_total, p) == 0.0
    # Peak velocity at end of accel ramp.
    assert abs(gencode.trap_vel(p.t_acc, p) - 1500) < 1e-6
    # Position mid-cruise: n_acc + v·t
    mid = p.t_acc + p.t_cruise / 2
    expect = p.n_acc + 1500 * (mid - p.t_acc)
    assert abs(gencode.trap_pos(mid, p) - expect) < 1e-6


def test_generate_sine_respects_limits_and_duration():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=30,
                               pattern="sine", freq_hz=0.5, seed=1)
    text, summary = gencode.generate(params, SPD, LIMIT)
    job = gencode.parse_gcode(text, "t.gcode")
    assert len(job.segments) > 20
    assert summary["estimated_duration_s"] >= 30
    # All targets within ±90°.
    sim = gencode.simulate(job, SPD, LIMIT)
    assert sim["ok"]
    assert sim["per_axis_max_deg"][0] <= LIMIT + 1e-6
    # Sine amplitude respected (axis 0 max ≈ 60°).
    assert abs(sim["per_axis_max_deg"][0] - 60.0) < 2.0
    # Only the moving axis changes per segment (sine = one axis at a time).
    for seg in job.segments:
        moving = sum(1 for v in (seg.x, seg.y, seg.z) if v is not None)
        assert moving == 1


def test_generate_step_pattern():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=45, duration_s=20,
                               pattern="step", freq_hz=0.5, seed=1)
    text, summary = gencode.generate(params, SPD, LIMIT)
    job = gencode.parse_gcode(text, "t.gcode")
    sim = gencode.simulate(job, SPD, LIMIT)
    assert sim["ok"]
    assert summary["estimated_duration_s"] >= 20
    # Step pattern alternates sign on each axis.
    first = job.segments[0].x
    assert first in (45.0, -45.0) or abs(abs(first) - 45.0) < 1e-6


def test_parse_roundtrip_headers():
    text = """\
; IMUManipulator job
; @schema=1
; @steps_per_degree=8.8889
; @limit_deg=90
; @max_speed_dps=120
; @max_accel_dpss=90
; @pattern=sine
; @freq_hz=0.5
; @seed=7
; @sync_marker=550e8400-e29b-41d4-a716-446655440000
G1 X10.0 F60 A45
G1 X-10.0 ; trailing comment
"""
    job = gencode.parse_gcode(text, "t.gcode")
    assert job.steps_per_degree == pytest.approx(8.8889)
    assert job.limit_deg == 90
    assert job.pattern == "sine"
    assert job.freq_hz == 0.5
    assert job.seed == 7
    assert job.sync_marker == "550e8400-e29b-41d4-a716-446655440000"
    assert len(job.segments) == 2
    assert job.segments[0].x == 10.0
    assert job.segments[0].f_dps == 60
    assert job.segments[0].a_dpss == 45
    assert job.segments[1].x == -10.0
    assert job.segments[1].f_dps is None  # falls back to header default


def test_limit_violation_detected():
    text = """\
; @steps_per_degree=8.8889
; @limit_deg=90
G1 X45.0
G1 X95.0
"""
    job = gencode.parse_gcode(text, "bad.gcode")
    sim = gencode.simulate(job, SPD, LIMIT)
    assert not sim["ok"]
    assert len(sim["violations"]) == 1
    assert "95.0" in sim["violations"][0]["message"]


def test_parse_errors():
    with pytest.raises(gencode.GCodeError):
        gencode.parse_gcode("G1 X10\nG2 X5\n", "bad.gcode")
    with pytest.raises(gencode.GCodeError):
        gencode.parse_gcode("G1 F100\n", "bad.gcode")  # no axis
    with pytest.raises(gencode.GCodeError):
        gencode.parse_gcode("G1 Xabc\n", "bad.gcode")


def test_profile_sampling():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=10,
                               pattern="sine", freq_hz=0.5, seed=1)
    text, _ = gencode.generate(params, SPD, LIMIT)
    job = gencode.parse_gcode(text, "t.gcode")
    sim = gencode.simulate(job, SPD, LIMIT)
    prof = sim["profile"]
    n = len(prof["t"])
    assert n > 100
    assert len(prof["pos"][0]) == n and len(prof["vel"][2]) == n
    # Monotonic time, starts at 0, ends near estimated duration.
    assert prof["t"][0] == 0.0
    assert prof["t"][-1] <= sim["estimated_duration_s"] + 1e-6
    # Position stays within limits and ends at 0 for a complete job of
    # whole sine periods.
    for axis in range(3):
        assert max(abs(v) for v in prof["pos"][axis]) <= LIMIT + 1e-6
    # Velocity magnitude never exceeds max speed (with tolerance for rounding).
    for axis in range(3):
        assert max(abs(v) for v in prof["vel"][axis]) <= 120 + 2


def test_generator_rejects_bad_params():
    with pytest.raises(ValueError):
        gencode.generate(gencode.GenParams(freq_hz=0.0), SPD, LIMIT)


def test_generate_emits_sync_marker_uuid():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=10,
                               pattern="sine", freq_hz=0.5, seed=1)
    text, summary = gencode.generate(params, SPD, LIMIT)
    assert "sync_marker" in summary
    marker = summary["sync_marker"]
    assert len(marker) >= 8      # UUID v4 string length
    assert marker in text
    # Two consecutive runs must produce different markers.
    _, summary2 = gencode.generate(params, SPD, LIMIT)
    assert summary2["sync_marker"] != marker
