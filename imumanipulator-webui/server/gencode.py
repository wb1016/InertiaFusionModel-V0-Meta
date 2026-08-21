"""GCode generation, parsing and kinematic simulation.

Units: the GCode file is in **degrees**, absolute and relative to the zero
pose.  Conversion to firmware-relative steps happens in the executor using
`steps_per_degree`.  All kinematic math below is computed in **steps** to
mirror the firmware's trapezoidal ramp (imumanipulator.ino `motorMoveStart` /
`motorStep`).
"""

from __future__ import annotations

import math
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any

from . import fwproto

SCHEMA = 1


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
#  Trapezoid kinematics (steps domain) — mirrors the firmware formulas
# ---------------------------------------------------------------------------

@dataclass
class TrapProfile:
    steps: float          # total |steps|
    v: float              # requested max speed (steps/s)
    a: float              # accel (steps/s²)
    t_acc: float          # accel ramp duration (s)
    t_cruise: float       # cruise duration (s)
    t_total: float        # whole move duration (s)
    v_peak: float         # actually reached peak speed (steps/s)
    n_acc: float          # accel distance (steps)


def trap_profile(steps: int, v: int, a: int) -> TrapProfile:
    """Continuous approximation of the firmware's integer step ramp.

    Firmware: n_acc = V²/(2A); if 2·n_acc ≥ S → triangular (peak speed never
    reached), else trapezoidal.  Same decision here, in continuous time.
    """
    s = float(abs(steps))
    if s == 0:
        return TrapProfile(0.0, float(v), float(a), 0.0, 0.0, 0.0, 0.0, 0.0)
    accel_dist = v * v / (2.0 * a)
    if 2.0 * accel_dist >= s:
        v_peak = math.sqrt(s * a)
        t_acc = v_peak / a
        t_cruise = 0.0
    else:
        v_peak = float(v)
        t_acc = v / a
        t_cruise = (s - 2.0 * accel_dist) / v
    return TrapProfile(s, float(v), float(a), t_acc, t_cruise,
                       2.0 * t_acc + t_cruise, v_peak, accel_dist)


def trap_pos(t: float, p: TrapProfile) -> float:
    """Position in |steps| at time t within the move (0..t_total)."""
    if t <= 0.0:
        return 0.0
    if t >= p.t_total:
        return p.steps
    if t <= p.t_acc:
        return 0.5 * p.a * t * t
    if t <= p.t_acc + p.t_cruise:
        return p.n_acc + p.v_peak * (t - p.t_acc)
    tr = p.t_total - t
    return p.steps - 0.5 * p.a * tr * tr


def trap_vel(t: float, p: TrapProfile) -> float:
    """Speed in steps/s at time t within the move."""
    if t <= 0.0 or t >= p.t_total:
        return 0.0
    if t <= p.t_acc:
        return p.a * t
    if t <= p.t_acc + p.t_cruise:
        return p.v_peak
    return p.a * (p.t_total - t)


def trap_acc(t: float, p: TrapProfile) -> float:
    """Acceleration in steps/s² at time t within the move."""
    if t <= 0.0 or t >= p.t_total:
        return 0.0
    if t < p.t_acc:
        return p.a
    if t < p.t_acc + p.t_cruise:
        return 0.0
    return -p.a


# ---------------------------------------------------------------------------
#  Generation
# ---------------------------------------------------------------------------

@dataclass
class GenParams:
    max_speed_dps: float = 120.0
    max_accel_dpss: float = 90.0
    max_disp_deg: float = 60.0
    duration_s: float = 60.0
    pattern: str = "sine"
    freq_hz: float = 0.5
    seed: int = 1
    sample_dt_s: float = 0.2
    max_seg_deg: float = 15.0


def _to_steps(deg: float, spd: float) -> int:
    return round(deg * spd)


def _speed_steps(dps: float, spd: float) -> int:
    return int(clamp(round(dps * spd), fwproto.FIRMWARE_MIN_SPEED,
                     fwproto.FIRMWARE_MAX_SPEED_STEPS_S))


def _accel_steps(dpss: float, spd: float) -> int:
    return int(clamp(round(dpss * spd), fwproto.FIRMWARE_MIN_ACCEL, 1_000_000))


def _sine_segments(params: GenParams, spd: float, limit_deg: float) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Sine sweep: one axis at a time, full periods, cycling X→Y→Z until the
    estimated total duration reaches the target."""
    amp = clamp(params.max_disp_deg, 1.0, min(limit_deg, 180.0))
    if params.freq_hz <= 0:
        raise ValueError("freq_hz must be > 0")
    period = 1.0 / params.freq_hz
    max_rate = amp * 2.0 * math.pi * params.freq_hz
    dt = min(params.sample_dt_s, params.max_seg_deg / max_rate) if max_rate > 0 else params.sample_dt_s

    segments: list[dict[str, Any]] = []
    est = 0.0
    axis = 0
    axis_min = [0.0, 0.0, 0.0]
    axis_max = [0.0, 0.0, 0.0]

    while est < params.duration_s:
        # One full period on the current axis, starting/ending at 0°.
        t = 0.0
        prev_deg = 0.0
        while t < period - 1e-9:
            t2 = min(t + dt, period)
            deg = amp * math.sin(2.0 * math.pi * params.freq_hz * t2)
            delta = deg - prev_deg
            local_speed = abs(delta) / (t2 - t)
            f_dps = clamp(min(params.max_speed_dps, local_speed * 1.2), 1.0, params.max_speed_dps)
            seg = {"x": None, "y": None, "z": None,
                   "f_dps": round(f_dps, 1), "a_dpss": params.max_accel_dpss}
            seg[("x", "y", "z")[axis]] = round(deg, 4)
            segments.append(seg)

            d_steps = abs(_to_steps(deg, spd) - _to_steps(prev_deg, spd))
            v_steps = _speed_steps(f_dps, spd)
            a_steps = _accel_steps(params.max_accel_dpss, spd)
            est += trap_profile(d_steps, v_steps, a_steps).t_total

            axis_min[axis] = min(axis_min[axis], deg)
            axis_max[axis] = max(axis_max[axis], deg)
            prev_deg = deg
            t = t2
        axis = (axis + 1) % 3
        if est <= 0.0:  # pathological safety net
            raise ValueError("generator made no progress")

    summary = {
        "segments": len(segments),
        "estimated_duration_s": round(est, 3),
        "target_duration_s": params.duration_s,
        "amp_deg": round(amp, 3),
        "pattern": "sine",
        "freq_hz": params.freq_hz,
        "seed": params.seed,
        "per_axis_range_deg": [round(axis_min[i], 3) for i in range(3)],
        "per_axis_max_deg": [round(axis_max[i], 3) for i in range(3)],
        "peak_speed_dps": params.max_speed_dps,
        "peak_accel_dpss": params.max_accel_dpss,
    }
    return segments, summary


def _step_segments(params: GenParams, spd: float, limit_deg: float) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Step sequence: alternate ±amp slews per axis, cycling X→Y→Z."""
    amp = clamp(params.max_disp_deg, 1.0, min(limit_deg, 180.0))
    segments: list[dict[str, Any]] = []
    est = 0.0
    axis = 0
    direction = 1.0
    axis_min = [0.0, 0.0, 0.0]
    axis_max = [0.0, 0.0, 0.0]
    prev = [0.0, 0.0, 0.0]

    while est < params.duration_s:
        target = direction * amp
        delta = abs(target - prev[axis])
        seg = {"x": None, "y": None, "z": None,
               "f_dps": params.max_speed_dps, "a_dpss": params.max_accel_dpss}
        seg[("x", "y", "z")[axis]] = round(target, 4)
        segments.append(seg)

        v_steps = _speed_steps(params.max_speed_dps, spd)
        a_steps = _accel_steps(params.max_accel_dpss, spd)
        est += trap_profile(_to_steps(delta, spd), v_steps, a_steps).t_total

        axis_min[axis] = min(axis_min[axis], target)
        axis_max[axis] = max(axis_max[axis], target)
        prev[axis] = target
        direction = -direction
        axis = (axis + 1) % 3

    summary = {
        "segments": len(segments),
        "estimated_duration_s": round(est, 3),
        "target_duration_s": params.duration_s,
        "amp_deg": round(amp, 3),
        "pattern": "step",
        "freq_hz": None,
        "seed": params.seed,
        "per_axis_range_deg": [round(axis_min[i], 3) for i in range(3)],
        "per_axis_max_deg": [round(axis_max[i], 3) for i in range(3)],
        "peak_speed_dps": params.max_speed_dps,
        "peak_accel_dpss": params.max_accel_dpss,
    }
    return segments, summary


def generate(params: GenParams, steps_per_degree: float, limit_deg: float) -> tuple[str, dict[str, Any]]:
    """Generate a .gcode job.  Returns (text, summary).

    The output always carries a `; @sync_marker=<UUID>` line.  The FusionHost
    recording-start command uses the same marker so post-hoc tooling can
    align the GCode job start with the start of the IMU/VQF data file.
    """
    if params.pattern == "step":
        segments, summary = _step_segments(params, steps_per_degree, limit_deg)
    else:
        segments, summary = _sine_segments(params, steps_per_degree, limit_deg)

    now = datetime.now(timezone.utc).isoformat(timespec="seconds")
    sync_marker = str(uuid.uuid4())
    summary["sync_marker"] = sync_marker
    lines = [
        "; IMUManipulator job",
        f"; @schema={SCHEMA}",
        f"; @generated={now}",
        f"; @steps_per_degree={steps_per_degree}",
        f"; @limit_deg={limit_deg}",
        f"; @max_speed_dps={params.max_speed_dps}",
        f"; @max_accel_dpss={params.max_accel_dpss}",
        f"; @target_duration_s={params.duration_s}",
        f"; @estimated_duration_s={summary['estimated_duration_s']}",
        f"; @pattern={summary['pattern']}",
        f"; @freq_hz={params.freq_hz if params.pattern == 'sine' else 'none'}",
        f"; @seed={params.seed}",
        f"; @sync_marker={sync_marker}",
        "",
    ]
    for seg in segments:
        parts = ["G1"]
        for key in ("x", "y", "z"):
            if seg[key] is not None:
                parts.append(f"{key.upper()}{seg[key]:.4f}")
        parts.append(f"F{seg['f_dps']:.1f}")
        parts.append(f"A{seg['a_dpss']:.1f}")
        lines.append(" ".join(parts))
    return "\n".join(lines) + "\n", summary


# ---------------------------------------------------------------------------
#  Parsing
# ---------------------------------------------------------------------------

@dataclass
class Segment:
    lineno: int
    x: float | None = None
    y: float | None = None
    z: float | None = None
    f_dps: float | None = None
    a_dpss: float | None = None


@dataclass
class Job:
    name: str
    segments: list[Segment] = field(default_factory=list)
    steps_per_degree: float = 8.8889
    limit_deg: float = 90.0
    max_speed_dps: float = 120.0
    max_accel_dpss: float = 90.0
    target_duration_s: float | None = None
    estimated_duration_s: float | None = None
    pattern: str = "unknown"
    freq_hz: float | None = None
    seed: int | None = None
    sync_marker: str | None = None


class GCodeError(ValueError):
    pass


def parse_gcode(text: str, name: str = "job.gcode") -> Job:
    """Parse a job file into a Job object."""
    job = Job(name=name)
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith(";"):
            if line.startswith("; @"):
                key, _, value = line[3:].partition("=")
                key, value = key.strip(), value.strip()
                try:
                    if key == "steps_per_degree":
                        job.steps_per_degree = float(value)
                    elif key == "limit_deg":
                        job.limit_deg = float(value)
                    elif key == "max_speed_dps":
                        job.max_speed_dps = float(value)
                    elif key == "max_accel_dpss":
                        job.max_accel_dpss = float(value)
                    elif key == "target_duration_s":
                        job.target_duration_s = float(value)
                    elif key == "estimated_duration_s":
                        job.estimated_duration_s = float(value)
                    elif key == "pattern":
                        job.pattern = value
                    elif key == "freq_hz" and value not in ("none", ""):
                        job.freq_hz = float(value)
                    elif key == "seed":
                        job.seed = int(value)
                    elif key == "sync_marker":
                        job.sync_marker = value
                except ValueError:
                    pass  # tolerate malformed metadata
            continue
        # Strip a trailing comment from a move line.
        if ";" in line:
            line = line.split(";", 1)[0].strip()
        tokens = line.split()
        if not tokens:
            continue
        cmd = tokens[0].upper()
        if cmd not in ("G0", "G1"):
            raise GCodeError(f"line {lineno}: unsupported command {tokens[0]!r}")
        seg = Segment(lineno=lineno)
        for tok in tokens[1:]:
            key, val = tok[0].upper(), tok[1:]
            try:
                num = float(val)
            except ValueError:
                raise GCodeError(f"line {lineno}: bad value in {tok!r}")
            if key == "X":
                seg.x = num
            elif key == "Y":
                seg.y = num
            elif key == "Z":
                seg.z = num
            elif key == "F":
                seg.f_dps = num
            elif key == "A":
                seg.a_dpss = num
            else:
                raise GCodeError(f"line {lineno}: unknown parameter {tok!r}")
        if seg.x is None and seg.y is None and seg.z is None:
            raise GCodeError(f"line {lineno}: move without any axis")
        job.segments.append(seg)
    if not job.segments:
        raise GCodeError("file contains no moves")
    return job


# ---------------------------------------------------------------------------
#  Simulation / validation
# ---------------------------------------------------------------------------

def simulate(job: Job, steps_per_degree: float, limit_deg: float) -> dict[str, Any]:
    """Walk the whole job from the zero pose.

    Returns a dict with validation results, per-segment timing info and a
    sampled profile (position/velocity) used for the UI preview chart.
    """
    limit_steps = round(limit_deg * steps_per_degree)
    positions = [0, 0, 0]  # steps
    violations: list[dict[str, Any]] = []
    segment_infos: list[dict[str, Any]] = []
    axis_min = [0.0, 0.0, 0.0]
    axis_max = [0.0, 0.0, 0.0]

    for seg in job.segments:
        v_steps = _speed_steps(seg.f_dps if seg.f_dps is not None else job.max_speed_dps,
                               steps_per_degree)
        a_steps = _accel_steps(seg.a_dpss if seg.a_dpss is not None else job.max_accel_dpss,
                               steps_per_degree)
        axes: dict[int, dict[str, Any]] = {}
        for idx, deg in ((0, seg.x), (1, seg.y), (2, seg.z)):
            if deg is None:
                continue
            target = _to_steps(deg, steps_per_degree)
            if abs(target) > limit_steps:
                violations.append({
                    "lineno": seg.lineno, "axis": "XYZ"[idx], "deg": deg,
                    "message": (f"target {deg}° exceeds ±{limit_deg}° limit "
                                f"({target} steps vs ±{limit_steps})"),
                })
                continue
            delta = target - positions[idx]
            if delta == 0:
                positions[idx] = target
                continue
            prof = trap_profile(delta, v_steps, a_steps)
            sign = 1 if delta > 0 else -1
            axes[idx] = {"sign": sign, "start_steps": positions[idx],
                         "end_steps": target, "prof": prof,
                         "v_steps": v_steps, "a_steps": a_steps}
            positions[idx] = target
            d = target / steps_per_degree
            axis_min[idx] = min(axis_min[idx], d)
            axis_max[idx] = max(axis_max[idx], d)
        if axes:
            segment_infos.append({"t_total": max(a["prof"].t_total for a in axes.values()),
                                  "axes": axes})

    estimated = sum(si["t_total"] for si in segment_infos)
    return {
        "ok": not violations,
        "violations": violations,
        "segments_total": len(job.segments),
        "move_segments": len(segment_infos),
        "estimated_duration_s": round(estimated, 3),
        "per_axis_min_deg": [round(v, 3) for v in axis_min],
        "per_axis_max_deg": [round(v, 3) for v in axis_max],
        "segment_infos": segment_infos,
        "profile": _sample_profile(segment_infos, estimated, steps_per_degree),
    }


def build_timeline(segment_infos: list[dict[str, Any]]) -> list[list[dict[str, Any]]]:
    """Flatten per-segment info into per-axis time-sorted entries (steps domain)."""
    timeline: list[list[dict[str, Any]]] = [[], [], []]
    t0 = 0.0
    for si in segment_infos:
        for axis, info in si["axes"].items():
            timeline[axis].append({
                "t0": t0, "t_end": t0 + info["prof"].t_total,
                "sign": info["sign"], "start_steps": info["start_steps"],
                "end_steps": info["end_steps"], "prof": info["prof"],
            })
        t0 += si["t_total"]
    return timeline


def _sample_profile(segment_infos: list[dict[str, Any]], total: float, spd: float,
                    base_dt: float = 0.04, max_points: int = 30000) -> dict[str, Any]:
    """Sample the commanded profile at ~25 Hz (scaled for long jobs).

    Returns {t: [...], pos: [[x..],[y..],[z..]] (deg), vel: [...] (deg/s)}.
    """
    dt = max(base_dt, total / max_points)
    n = int(total // dt) + 1
    t = [i * dt for i in range(n)]
    pos = [[0.0] * n for _ in range(3)]
    vel = [[0.0] * n for _ in range(3)]
    if not segment_infos or total <= 0:
        return {"t": t, "pos": pos, "vel": vel}

    timeline = build_timeline(segment_infos)
    ptr = [0, 0, 0]
    for i in range(n):
        tt = t[i]
        for axis in range(3):
            ents = timeline[axis]
            while ptr[axis] < len(ents) and ents[ptr[axis]]["t_end"] < tt:
                ptr[axis] += 1
            if ptr[axis] < len(ents):
                e = ents[ptr[axis]]
                if tt >= e["t0"]:
                    el = tt - e["t0"]
                    p = e["start_steps"] + e["sign"] * trap_pos(el, e["prof"])
                    v = e["sign"] * trap_vel(el, e["prof"])
                else:
                    p, v = float(e["start_steps"]), 0.0
            elif ents:
                p, v = float(ents[-1]["end_steps"]), 0.0
            else:
                p, v = 0.0, 0.0
            pos[axis][i] = p / spd
            vel[axis][i] = v / spd
    return {"t": t, "pos": pos, "vel": vel}
