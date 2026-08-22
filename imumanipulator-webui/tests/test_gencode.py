"""GCode generator / parser / kinematics tests (continuous-accel model)."""

import math

import pytest

from server import gencode
from server.config import Config

SPD = 8.8889
LIMIT = 90


def test_s_profile_triangular():
    p = gencode.s_profile(800, 1500, 800, 200000)
    assert p.t_cruise == 0.0
    assert p.V_peak < 1500
    assert p.t_total > 0
    assert gencode.s_vel(p, 0) == 0.0
    assert abs(gencode.s_vel(p, p.t_total)) < 1e-6
    assert abs(gencode.s_pos(p, p.t_total) - 800) < 1e-6


def test_s_profile_trapezoidal():
    p = gencode.s_profile(8000, 1500, 800, 200000)
    assert p.V_peak == 1500
    assert p.t_cruise > 0
    assert abs(gencode.s_pos(p, p.t_total) - 8000) < 1e-6


def test_generate_continuous_respects_limits_and_duration():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=30,
                               seg_rate_hz=10, seed=1)
    text, summary = gencode.generate(params, SPD, LIMIT)
    job = gencode.parse_gcode(text, "t.gcode")
    assert len(job.segments) > 100
    assert summary["estimated_duration_s"] >= 30
    sim = gencode.simulate(job, SPD, LIMIT)
    assert sim["ok"], sim["violations"]
    for axis in range(3):
        assert sim["per_axis_max_deg"][axis] <= LIMIT + 1e-6
    # All generated segments are continuous (G4).
    assert all(seg.kind == "cont" for seg in job.segments)


def test_generate_never_topics_executor_integer_domain():
    # The generator must never emit a job whose exact integer-step accumulation
    # (what the executor sends and the firmware runs) exceeds max_disp.
    for md in (20, 22, 45, 60):
        for seed in (1, 6765, 6766):
            p = gencode.GenParams(max_speed_dps=45, max_accel_dpss=45,
                                  max_disp_deg=md, duration_s=30,
                                  seg_rate_hz=10, seed=seed)
            text, _ = gencode.generate(p, SPD, LIMIT)
            job = gencode.parse_gcode(text, "t.gcode")
            pos = [0.0]*3
            peak = [0.0]*3
            for seg in job.segments:
                wire_a = [round(seg.ax*SPD), round(seg.ay*SPD), round(seg.az*SPD)]
                wire_v = [round(seg.vx*SPD), round(seg.vy*SPD), round(seg.vz*SPD)]
                for i in range(3):
                    pos[i] += wire_v[i]*seg.dt + 0.5*wire_a[i]*seg.dt*seg.dt
                    peak[i] = max(peak[i], abs(pos[i]))
            for i in range(3):
                assert peak[i] <= md*SPD + 1e-6, \
                    f"max_disp={md} seed={seed} axis{i} peak {peak[i]/SPD:.2f}"


def test_generate_rejects_invalid_bounds():
    # The self-check must refuse a segment whose exact integer-step accumulation
    # would exceed max_disp (here a 100 deg/s drift over 1s far exceeds a -1 deg
    # bound), proving the generator no longer can emit an over-traveling job.
    with pytest.raises(gencode.GCodeError):
        gencode._validate_cont_bounds([{"x": 0.0, "y": 0.0, "z": 0.0,
                                       "ax": 0.0, "ay": 0.0, "az": 0.0,
                                       "vx": 100.0 * SPD, "vy": 0.0, "vz": 0.0,
                                       "dt": 1.0}], SPD, -1)


def test_generate_is_random_but_reproducible():
    p = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                          max_disp_deg=60, duration_s=10,
                          seg_rate_hz=10, seed=42)
    t1, _ = gencode.generate(p, SPD, LIMIT)
    t2, _ = gencode.generate(p, SPD, LIMIT)
    assert _strip_marker(t1) == _strip_marker(t2)
    p2 = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                           max_disp_deg=60, duration_s=10,
                           seg_rate_hz=10, seed=43)
    t3, _ = gencode.generate(p2, SPD, LIMIT)
    assert _strip_marker(t1) != _strip_marker(t3)


def _strip_marker(text):
    return "\n".join(l for l in text.splitlines()
                      if not l.startswith("; @sync_marker"))


def test_parse_roundtrip_headers():
    text = """\
; IMUManipulator job
; @schema=2
; @steps_per_degree=8.8889
; @limit_deg=90
; @max_speed_dps=120
; @max_accel_dpss=90
; @seg_rate_hz=10
; @seed=7
; @sync_marker=550e8400-e29b-41d4-a716-446655440000
G4 X10.0 Y0.0 Z0.0 AX5.0 AY-2.0 AZ0.0 VX1.0 VY0.5 VZ0.0 D0.1000
G4 X11.0 Y0.5 Z0.0 AX3.0 AY1.0 AZ0.0 VX1.5 VY0.6 VZ0.0 D0.1000
"""
    job = gencode.parse_gcode(text, "t.gcode")
    assert job.steps_per_degree == pytest.approx(8.8889)
    assert job.limit_deg == 90
    assert job.seg_rate_hz == 10
    assert job.seed == 7
    assert job.sync_marker == "550e8400-e29b-41d4-a716-446655440000"
    assert len(job.segments) == 2
    assert job.segments[0].kind == "cont"
    assert job.segments[0].x == 10.0
    assert job.segments[0].ax == 5.0
    assert job.segments[0].dt == pytest.approx(0.1)


def test_parse_errors():
    with pytest.raises(gencode.GCodeError):
        gencode.parse_gcode("G1 F100\n", "bad.gcode")  # no axis
    with pytest.raises(gencode.GCodeError):
        gencode.parse_gcode("G1 Xabc\n", "bad.gcode")


def test_profile_sampling():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=10,
                               seg_rate_hz=10, seed=1)
    text, _ = gencode.generate(params, SPD, LIMIT)
    job = gencode.parse_gcode(text, "t.gcode")
    sim = gencode.simulate(job, SPD, LIMIT)
    prof = sim["profile"]
    n = len(prof["t"])
    assert n > 100
    assert len(prof["pos"][0]) == n and len(prof["vel"][2]) == n
    assert prof["t"][0] == 0.0
    assert prof["t"][-1] <= sim["estimated_duration_s"] + 1e-6
    for axis in range(3):
        assert max(abs(v) for v in prof["pos"][axis]) <= LIMIT + 1e-6


def test_generator_rejects_bad_params():
    with pytest.raises(ValueError):
        gencode.generate(gencode.GenParams(max_accel_dpss=0), SPD, LIMIT)


def test_generate_emits_sync_marker_uuid():
    params = gencode.GenParams(max_speed_dps=120, max_accel_dpss=90,
                               max_disp_deg=60, duration_s=10,
                               seg_rate_hz=10, seed=1)
    text, summary = gencode.generate(params, SPD, LIMIT)
    assert "sync_marker" in summary
    marker = summary["sync_marker"]
    assert len(marker) >= 8
    assert marker in text
    _, summary2 = gencode.generate(params, SPD, LIMIT)
    assert summary2["sync_marker"] != marker