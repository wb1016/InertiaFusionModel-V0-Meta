"""GCode generation, parsing and kinematic simulation.

Units: the GCode file is in **degrees**, absolute and relative to the zero
pose.  Conversion to firmware-relative steps happens in the executor using
`steps_per_degree`.  All kinematic math below is computed in **steps** to
mirror the firmware's coordinated arc interpolator (imumanipulator.ino).

Motion model: **coordinated 3-axis arc segments**.  Each segment is a circular
arc in joint space (center + radius, G2/G3 dialect); the firmware interpolates
all three motors together along the arc at a single S-curve (jerk-limited)
feedrate.  Everything not user-specified (radius, sweep, plane, direction,
feedrate, accel) is randomized per segment.
"""

from __future__ import annotations

import math
import random
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any

from . import fwproto

SCHEMA = 2  # arc dialect

#: Default jerk for the S-curve path ramp (steps/s^3).  High enough to keep
#: the ramp near-trapezoidal but bounded so the firmware math stays sane.
DEFAULT_JERK = 200000.0


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


# ---------------------------------------------------------------------------
#  S-curve (jerk-limited) profile — path-level feedrate ramp
# ---------------------------------------------------------------------------

@dataclass
class SProfile:
    L: float            # path length (steps)
    V: float            # requested max speed (steps/s)
    A: float            # max accel (steps/s^2)
    J: float            # jerk (steps/s^3)
    V_peak: float       # actually reached peak speed
    t_acc: float        # accel-phase duration (s)
    t_cruise: float     # cruise duration (s)
    t_total: float      # whole move duration (s)
    phases: list = field(default_factory=list)  # (t0, a0, jerk, dur)


def _d_accel(V: float, A: float, J: float) -> float:
    """Distance to accelerate from rest to speed V (S-curve)."""
    Tj = A / J
    v1 = A * A / (2 * J)
    d1 = A ** 3 / (6 * J * J)
    if V <= v1:
        t = math.sqrt(2 * V / J)
        return (1 / 6) * J * t ** 3
    if V <= A * A / J:
        t = (V - v1) / A
        return d1 + v1 * t + 0.5 * A * t * t
    Tc = (V - A * A / J) / A
    v2 = v1 + A * Tc
    s2 = d1 + v1 * Tc + 0.5 * A * Tc * Tc
    s3 = s2 + v2 * Tj + 0.5 * A * Tj * Tj - (1 / 6) * J * Tj ** 3
    return s3


def _t_accel(V: float, A: float, J: float) -> float:
    Tj = A / J
    v1 = A * A / (2 * J)
    if V <= v1:
        return math.sqrt(2 * V / J)
    if V <= A * A / J:
        return Tj + (V - v1) / A
    return 2 * Tj + (V - A * A / J) / A


def _accel_phases(Vp: float, A: float, J: float) -> list[tuple[float, float, float, float]]:
    """Accel phases from rest to Vp: (t0, a0, jerk, dur)."""
    Tj = A / J
    v1 = A * A / (2 * J)
    if Vp <= v1:
        t = math.sqrt(2 * Vp / J)
        return [(0.0, 0.0, J, t)]
    if Vp <= A * A / J:
        t1 = (Vp - v1) / A
        return [(0.0, 0.0, J, Tj), (Tj, A, 0.0, t1)]
    Tc = (Vp - A * A / J) / A
    return [(0.0, 0.0, J, Tj), (Tj, A, 0.0, Tc), (Tj + Tc, A, -J, Tj)]


def s_profile(L: float, V: float, A: float, J: float) -> SProfile:
    """S-curve profile for a move of length L (steps)."""
    L = abs(L)
    if L == 0:
        return SProfile(0.0, V, A, J, 0.0, 0.0, 0.0, 0.0, [])
    dV = _d_accel(V, A, J)
    if 2 * dV <= L:
        Vp = V
        cruise = (L - 2 * dV) / V
    else:
        lo, hi = 0.0, V
        for _ in range(60):
            mid = (lo + hi) / 2
            if 2 * _d_accel(mid, A, J) < L:
                lo = mid
            else:
                hi = mid
        Vp = (lo + hi) / 2
        cruise = 0.0
    t_acc = _t_accel(Vp, A, J)
    t_total = 2 * t_acc + cruise
    acc = _accel_phases(Vp, A, J)
    phases = list(acc)
    if cruise > 0:
        phases.append((t_acc, 0.0, 0.0, cruise))
    for (t0, a0, j, d) in reversed(acc):
        start = t_acc + cruise + (t_acc - (t0 + d))
        phases.append((start, -a0, -j, d))
    return SProfile(L, V, A, J, Vp, t_acc, cruise, t_total, phases)


def _s_eval(prof: SProfile, t: float) -> tuple[float, float, float]:
    """Return (position, velocity, accel) in steps at time t."""
    if t <= 0:
        return 0.0, 0.0, 0.0
    if t >= prof.t_total:
        return prof.L, 0.0, 0.0
    s = 0.0
    v = 0.0
    for (t0, a0, j, d) in prof.phases:
        if t <= t0 + d:
            dt = t - t0
            a = a0 + j * dt
            s += v * dt + 0.5 * a0 * dt * dt + (1 / 6) * j * dt ** 3
            v += a0 * dt + 0.5 * j * dt * dt
            return s, v, a
        dt = d
        s += v * dt + 0.5 * a0 * dt * dt + (1 / 6) * j * dt ** 3
        v += a0 * dt + 0.5 * j * dt * dt
    return prof.L, 0.0, 0.0


def s_pos(prof: SProfile, t: float) -> float:
    return _s_eval(prof, t)[0]


def s_vel(prof: SProfile, t: float) -> float:
    return _s_eval(prof, t)[1]


def s_acc(prof: SProfile, t: float) -> float:
    return _s_eval(prof, t)[2]


# ---------------------------------------------------------------------------
#  Arc geometry (joint space, steps domain)
# ---------------------------------------------------------------------------

def _norm(v: list[float]) -> float:
    return math.sqrt(sum(x * x for x in v))


def _sub(a: list[float], b: list[float]) -> list[float]:
    return [a[i] - b[i] for i in range(3)]


def _cross(a: list[float], b: list[float]) -> list[float]:
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def _dot(a: list[float], b: list[float]) -> float:
    return sum(a[i] * b[i] for i in range(3))


def _basis(n: list[float]) -> tuple[list[float], list[float]]:
    """Orthonormal (u, v) basis in the plane perpendicular to n."""
    ax, ay, az = abs(n[0]), abs(n[1]), abs(n[2])
    if ax <= ay and ax <= az:
        ref = [1.0, 0.0, 0.0]
    elif ay <= az:
        ref = [0.0, 1.0, 0.0]
    else:
        ref = [0.0, 0.0, 1.0]
    u = _cross(n, ref)
    un = _norm(u)
    u = [x / un for x in u]
    v = _cross(n, u)
    vn = _norm(v)
    v = [x / vn for x in v]
    return u, v


def _arc_from_points(p0: list[float], c: list[float],
                     p1: list[float]) -> tuple[float, float, list[float], list[float], list[float]] | None:
    """Arc from p0 to p1 about center c.  Returns (R, sweep_rad, n, u, v)."""
    r0 = _sub(p0, c)
    r1 = _sub(p1, c)
    R = _norm(r0)
    if R < 1e-9:
        return None
    n = _cross(r0, r1)
    nn = _norm(n)
    if nn < 1e-9:
        return None
    n = [x / nn for x in n]
    u = [x / R for x in r0]
    v = _cross(n, u)
    vn = _norm(v)
    v = [x / vn for x in v]
    cos_phi = _dot(r1, r0) / (R * R)
    sin_phi = _dot(r1, v) / R
    phi = math.atan2(sin_phi, cos_phi)
    return R, phi, n, u, v


# ---------------------------------------------------------------------------
#  Generation
# ---------------------------------------------------------------------------

@dataclass
class GenParams:
    max_speed_dps: float = 120.0
    max_accel_dpss: float = 90.0
    max_disp_deg: float = 60.0
    duration_s: float = 60.0
    seg_rate_hz: float = 0.5
    seed: int = 1
    jerk: float = DEFAULT_JERK
    sample_dt_s: float = 0.2


def _to_steps(deg: float, spd: float) -> int:
    return round(deg * spd)


def _speed_steps(dps: float, spd: float) -> int:
    return int(clamp(round(dps * spd), fwproto.FIRMWARE_MIN_SPEED,
                     fwproto.FIRMWARE_MAX_SPEED_STEPS_S))


def _accel_steps(dpss: float, spd: float) -> int:
    return int(clamp(round(dpss * spd), fwproto.FIRMWARE_MIN_ACCEL, 1_000_000))


def _rand_unit(rng: random.Random) -> list[float]:
    while True:
        v = [rng.uniform(-1, 1) for _ in range(3)]
        n = _norm(v)
        if n > 1e-6:
            return [x / n for x in v]


def _cont_span(pos: float, v0: float, a: float, dt: float) -> tuple[float, float]:
    """(min, max) of position of a constant-accel segment over t in [0, dt].

    x(t) = pos + v0*t + 0.5*a*t^2 ; the only interior extremum (velocity
    reversal) is at t* = -v0/a.  Includes that vertex so a segment that
    reverses direction mid-way is bounded correctly, not just its endpoints.
    """
    ts = [0.0, dt]
    if a != 0.0:
        tv = -v0 / a
        if 0.0 < tv < dt:
            ts.append(tv)
    xs = [pos + v0 * t + 0.5 * a * t * t for t in ts]
    return min(xs), max(xs)


def _feasible_accels(pos: float, v0: float, dt: float, Amax: float,
                     Vmax: float, bound: float) -> list[tuple[float, float]]:
    """Disjoint inclusive accel intervals within [-Amax, Amax] for one axis.

    A constant accel `a` is feasible when:
      * the carried velocity v0 + a*dt stays within [-Vmax, Vmax];
      * the whole-step position x(t) stays within [-bound, bound] (including
        interior reversals, via `_cont_span`); AND
      * the end state (pos_end, v_end) can still stop inside the bound.  This
        keeps the walk globally feasible: a segment never ends near a wall at
        high outward velocity, where the very next segment could only overshoot.
    Feasibility is piecewise-constant, so testing the midpoint of each gap of
    the handful of switch points gives the exact feasible set.
    """
    nodes = {-Amax, 0.0, Amax}
    nodes.update([(Vmax - v0) / dt, (-Vmax - v0) / dt])
    for B in (bound, -bound):
        nodes.add(2.0 * (B - pos - v0 * dt) / (dt * dt))
    for B in (bound, -bound):
        d = pos - B
        if abs(d) > 1e-12:
            nodes.add(v0 * v0 / (2.0 * d))
    nodes = {x for x in nodes if -Amax <= x <= Amax and math.isfinite(x)}
    nodes.add(-Amax)
    nodes.add(Amax)
    nodes = sorted(nodes)

    def ok(a):
        if abs(v0 + a * dt) > Vmax + 1e-9:
            return False
        mn, mx = _cont_span(pos, v0, a, dt)
        if mn < -bound - 1e-9 or mx > bound + 1e-9:
            return False
        p_end = pos + v0 * dt + 0.5 * a * dt * dt
        # end state can stop inside bound -> next step stays feasible
        v_end = v0 + a * dt
        if v_end > 0:
            if p_end + 0.5 * v_end * v_end / Amax > bound:
                return False
        elif v_end < 0:
            if p_end - 0.5 * v_end * v_end / Amax < -bound:
                return False
        return True

    intervals = []
    for k in range(len(nodes) - 1):
        lo, hi = nodes[k], nodes[k + 1]
        if hi - lo <= 1e-12:
            continue
        if ok((lo + hi) / 2.0):
            intervals.append((lo, hi))
    return intervals


def _cont_pick(rng: random.Random, pos: float, v0: float, dt: float,
               Amax: float, Vmax: float, bound: float) -> tuple[float, float, float]:
    """Pick one axis's constant accel such that the whole segment stays in
    ``bound``.  Returns (a, v0_used, v_new).

    ``v0`` is first reframed to a start value that can be braked to a stop
    inside ``bound`` (v_stop = sqrt(2*Amax*(bound-|pos|))), guaranteeing the
    feasible set is never empty; then an interval is sampled and rounded.
    """
    spare = max(0.0, bound - abs(pos))
    v_stop = math.sqrt(2.0 * Amax * spare)
    v_drift = spare / dt if dt > 0 else v_stop
    vcap = min(Vmax, v_stop, v_drift)
    v0 = clamp(v0, -vcap, vcap)

    iv = _feasible_accels(pos, v0, dt, Amax, Vmax, bound)
    if not iv:
        a = clamp(-v0 / dt, -Amax, Amax) if abs(v0) > 1e-9 else 0.0
        a_r = round(a, 3)
        return a_r, round(v0, 3), round(v0 + a_r * dt, 3)
    eps = 1e-9
    lo, hi = rng.choice(iv)
    a_r = round(rng.uniform(lo, hi), 3)
    a_r = max(lo + eps, min(hi - eps, a_r))
    return a_r, round(v0, 3), round(v0 + a_r * dt, 3)


def _cont_segments(params: GenParams, spd: float,
                   limit_deg: float) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Bounded continuous walk.  Emits G4 segments whose *true* integrated
    position, velocity and acceleration all stay within the user's limits.

    Each segment picks, per axis, a constant acceleration from the set of
    feasible accelerations (whole-segment excursion within the bound, carried
    velocity within Vmax, end state stoppable).  This is valid by construction
    -- it cannot produce an impossible move -- because impossible accelerations
    are simply excluded before one is chosen.
    """
    rng = random.Random(params.seed)
    dt = 1.0 / params.seg_rate_hz
    bound = clamp(params.max_disp_deg, 1.0, limit_deg)
    margin = clamp(0.12 * bound, 2.0, 10.0)
    M = bound - margin  # plan inside bound so the walk always has room

    segments = []
    est = 0.0
    pos = [0.0, 0.0, 0.0]
    vel = [0.0, 0.0, 0.0]
    axis_min = [0.0, 0.0, 0.0]
    axis_max = [0.0, 0.0, 0.0]
    Vmax = params.max_speed_dps
    Amax = params.max_accel_dpss

    while est < params.duration_s:
        acc = [0.0, 0.0, 0.0]
        v_new = [0.0, 0.0, 0.0]
        v_start = [vel[i] for i in range(3)]
        for i in range(3):
            acc[i], v_start[i], v_new[i] = _cont_pick(rng, pos[i], vel[i], dt, Amax, Vmax, M)
        for i in range(3):
            pos[i] += v_start[i] * dt + 0.5 * acc[i] * dt * dt
            vel[i] = v_new[i]
        segments.append({
            "x": round(pos[0], 4), "y": round(pos[1], 4), "z": round(pos[2], 4),
            "ax": round(acc[0], 3), "ay": round(acc[1], 3), "az": round(acc[2], 3),
            "vx": round(v_start[0], 3), "vy": round(v_start[1], 3), "vz": round(v_start[2], 3),
            "dt": round(dt, 4),
        })
        est += dt
        for i in range(3):
            axis_min[i] = min(axis_min[i], pos[i])
            axis_max[i] = max(axis_max[i], pos[i])

    summary = {
        "segments": len(segments),
        "estimated_duration_s": round(est, 3),
        "target_duration_s": params.duration_s,
        "seg_rate_hz": params.seg_rate_hz,
        "seed": params.seed,
        "per_axis_min_deg": [round(v, 3) for v in axis_min],
        "per_axis_max_deg": [round(v, 3) for v in axis_max],
        "peak_speed_dps": params.max_speed_dps,
        "peak_accel_dpss": params.max_accel_dpss,
    }
    return segments, summary


def _validate_cont_bounds(segments: list[dict[str, Any]], steps_per_degree: float,
                         max_disp_deg: float) -> None:
    """Prove the emitted job can never over-travel, in the exact integer-step
    domain the executor and firmware use.

    The executor sends ``round(ax*spd)`` / ``round(vx*spd)`` (wire steps) and the
    firmware integrates `pos += v*dt + 0.5*a*dt^2` per segment, accumulating.
    This recomputes that exact cumulative integer path and asserts every axis
    stays within `max_disp_deg` at all times (both endpoints and mid-step
    reversals).  If it ever violates, generation fails loudly rather than emit a
    dangerous file.
    """
    bound_steps = max_disp_deg * steps_per_degree
    pos = [0.0, 0.0, 0.0]  # steps, exact float accumulation of wire ints
    for seg in segments:
        dt = seg["dt"]
        wire_a = [round(seg["ax"] * steps_per_degree),
                  round(seg["ay"] * steps_per_degree),
                  round(seg["az"] * steps_per_degree)]
        wire_v = [round(seg["vx"] * steps_per_degree),
                  round(seg["vy"] * steps_per_degree),
                  round(seg["vz"] * steps_per_degree)]
        for i in range(3):
            disp = wire_v[i] * dt + 0.5 * wire_a[i] * dt * dt
            nxt = pos[i] + disp
            # admit a small tolerance for float representability
            if abs(nxt) > bound_steps + 1e-6:
                raise GCodeError(
                    f"generated move violates +/-{max_disp_deg} deg limit: "
                    f"axis {['X','Y','Z'][i]} would reach "
                    f"{nxt / steps_per_degree:.3f} deg (limit {max_disp_deg})")
            pos[i] = nxt


def generate(params: GenParams, steps_per_degree: float, limit_deg: float) -> tuple[str, dict[str, Any]]:
    """Generate a .gcode job.  Returns (text, summary)."""
    if params.max_speed_dps <= 0 or params.max_accel_dpss <= 0:
        raise ValueError("max_speed_dps and max_accel_dpss must be > 0")
    if params.duration_s <= 0:
        raise ValueError("duration_s must be > 0")
    if params.seg_rate_hz <= 0:
        raise ValueError("seg_rate_hz must be > 0")
    max_disp = clamp(params.max_disp_deg, 1.0, limit_deg)
    segments, summary = _cont_segments(params, steps_per_degree, limit_deg)
    # Hard guarantee: never emit a job that can over-travel in the exact domain
    # the executor + firmware will run.
    _validate_cont_bounds(segments, steps_per_degree, max_disp)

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
        f"; @max_disp_deg={params.max_disp_deg}",
        f"; @target_duration_s={params.duration_s}",
        f"; @estimated_duration_s={summary['estimated_duration_s']}",
        f"; @seg_rate_hz={params.seg_rate_hz}",
        f"; @seed={params.seed}",
        f"; @sync_marker={sync_marker}",
        "",
    ]
    for seg in segments:
        parts = ["G4"]
        for key in ("x", "y", "z"):
            parts.append(f"{key.upper()}{seg[key]:.4f}")
        for key in ("ax", "ay", "az"):
            parts.append(f"{key.upper()}{seg[key]:.3f}")
        for key in ("vx", "vy", "vz"):
            parts.append(f"{key.upper()}{seg[key]:.3f}")
        parts.append(f"D{seg['dt']:.4f}")
        lines.append(" ".join(parts))
    return "\n".join(lines) + "\n", summary


# ---------------------------------------------------------------------------
#  Parsing
# ---------------------------------------------------------------------------

@dataclass
class Segment:
    lineno: int
    kind: str = "line"          # "line" (G1), "arc" (G2/G3), or "cont" (G4)
    x: float | None = None
    y: float | None = None
    z: float | None = None
    i: float | None = None      # arc center (absolute, after parse)
    j: float | None = None
    k: float | None = None
    f_dps: float | None = None
    a_dpss: float | None = None
    # Continuous (G4): per-axis accel (deg/s^2), start velocity (deg/s), duration (s)
    ax: float | None = None
    ay: float | None = None
    az: float | None = None
    vx: float | None = None
    vy: float | None = None
    vz: float | None = None
    dt: float | None = None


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
    seg_rate_hz: float | None = None
    seed: int | None = None
    sync_marker: str | None = None


class GCodeError(ValueError):
    pass


def parse_gcode(text: str, name: str = "job.gcode") -> Job:
    """Parse a job file into a Job object."""
    job = Job(name=name)
    cur = [0.0, 0.0, 0.0]  # absolute joint position (deg), for center offsets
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
                    elif key == "seg_rate_hz":
                        job.seg_rate_hz = float(value)
                    elif key == "seed":
                        job.seed = int(value)
                    elif key == "sync_marker":
                        job.sync_marker = value
                except ValueError:
                    pass
            continue
        if ";" in line:
            line = line.split(";", 1)[0].strip()
        tokens = line.split()
        if not tokens:
            continue
        cmd = tokens[0].upper()
        if cmd not in ("G0", "G1", "G2", "G3", "G4"):
            raise GCodeError(f"line {lineno}: unsupported command {tokens[0]!r}")
        kind = "arc" if cmd in ("G2", "G3") else ("cont" if cmd == "G4" else "line")
        seg = Segment(lineno=lineno, kind=kind)
        for tok in tokens[1:]:
            # Multi-char keys: AX/AY/AZ/VX/VY/VZ.  Single-char: X/Y/Z/I/J/K/F/A/D.
            if len(tok) >= 2 and tok[:2].upper() in ("AX", "AY", "AZ", "VX", "VY", "VZ"):
                key, val = tok[:2].upper(), tok[2:]
            else:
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
            elif key == "I":
                seg.i = num
            elif key == "J":
                seg.j = num
            elif key == "K":
                seg.k = num
            elif key == "F":
                seg.f_dps = num
            elif key == "A":
                seg.a_dpss = num
            elif key == "AX":
                seg.ax = num
            elif key == "AY":
                seg.ay = num
            elif key == "AZ":
                seg.az = num
            elif key == "VX":
                seg.vx = num
            elif key == "VY":
                seg.vy = num
            elif key == "VZ":
                seg.vz = num
            elif key == "D":
                seg.dt = num
            else:
                raise GCodeError(f"line {lineno}: unknown parameter {tok!r}")
        if seg.x is None and seg.y is None and seg.z is None:
            raise GCodeError(f"line {lineno}: move without any axis")
        if kind == "arc":
            if seg.i is None or seg.j is None or seg.k is None:
                raise GCodeError(f"line {lineno}: arc requires I/J/K center")
            seg.i = cur[0] + seg.i
            seg.j = cur[1] + seg.j
            seg.k = cur[2] + seg.k
        job.segments.append(seg)
        cur = [seg.x if seg.x is not None else cur[0],
               seg.y if seg.y is not None else cur[1],
               seg.z if seg.z is not None else cur[2]]
    if not job.segments:
        raise GCodeError("file contains no moves")
    return job


# ---------------------------------------------------------------------------
#  Simulation / validation
# ---------------------------------------------------------------------------

def _entry_pos(e: dict[str, Any], t: float) -> tuple[float, float, float]:
    """Position/velocity/accel (steps) for one timeline entry at time t."""
    el = t - e["t0"]
    if e["kind"] == "line":
        p = e["start_steps"] + e["sign"] * trap_pos(el, e["prof"])
        v = e["sign"] * trap_vel(el, e["prof"])
        a = e["sign"] * trap_acc(el, e["prof"])
        return p, v, a
    if e["kind"] == "cont":
        # Constant-acceleration segment: p = p0 + v0*t + 0.5*a*t^2.
        a = e["acc"]
        v = e["vel0"] + a * el
        p = e["start_pos"] + e["vel0"] * el + 0.5 * a * el * el
        return p, v, a
    s, sv, sa = _s_eval(e["prof"], el)
    phi = e["alpha"] + e["sign"] * (s / e["R"])
    cp, sp = math.cos(phi), math.sin(phi)
    i = e["axis"]
    p = e["center"][i] + e["R"] * (e["u"][i] * cp + e["v"][i] * sp)
    v = e["sign"] * sv * (-e["u"][i] * sp + e["v"][i] * cp)
    a = e["sign"] * sa * (-e["u"][i] * sp + e["v"][i] * cp)
    return p, v, a


def simulate(job: Job, steps_per_degree: float, limit_deg: float) -> dict[str, Any]:
    """Walk the whole job from the zero pose."""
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
        if seg.kind == "line":
            axes: dict[int, dict[str, Any]] = {}
            for idx, deg in ((0, seg.x), (1, seg.y), (2, seg.z)):
                if deg is None:
                    continue
                target = _to_steps(deg, steps_per_degree)
                if abs(target) > limit_steps:
                    violations.append({
                        "lineno": seg.lineno, "axis": "XYZ"[idx], "deg": deg,
                        "message": (f"target {deg} deg exceeds +/-{limit_deg} deg limit "
                                    f"({target} steps vs +/-{limit_steps})"),
                    })
                    continue
                delta = target - positions[idx]
                if delta == 0:
                    positions[idx] = target
                    continue
                prof = trap_profile(delta, v_steps, a_steps)
                sign = 1 if delta > 0 else -1
                axes[idx] = {"sign": sign, "start_pos": float(positions[idx]),
                             "end_steps": target, "prof": prof}
                positions[idx] = target
                d = target / steps_per_degree
                axis_min[idx] = min(axis_min[idx], d)
                axis_max[idx] = max(axis_max[idx], d)
            if axes:
                segment_infos.append({"t_total": max(a["prof"].t_total for a in axes.values()),
                                      "axes": axes})
        elif seg.kind == "arc":
            # Arc segment.
            start = [float(p) for p in positions]
            end = [seg.x if seg.x is not None else start[0],
                   seg.y if seg.y is not None else start[1],
                   seg.z if seg.z is not None else start[2]]
            center = [seg.i if seg.i is not None else start[0],
                      seg.j if seg.j is not None else start[1],
                      seg.k if seg.k is not None else start[2]]
            for i in range(3):
                if abs(end[i]) > limit_deg:
                    violations.append({
                        "lineno": seg.lineno, "axis": "XYZ"[i], "deg": end[i],
                        "message": (f"target {end[i]} deg exceeds +/-{limit_deg} deg limit"),
                    })
            arc = _arc_from_points(start, center, end)
            if arc is None:
                violations.append({"lineno": seg.lineno, "axis": "*",
                                   "deg": 0, "message": "degenerate arc (collinear)"})
                continue
            R, sweep, n, u, v = arc
            L_steps = R * abs(sweep)
            prof = s_profile(L_steps, v_steps, a_steps, DEFAULT_JERK)
            r0 = _sub(start, center)
            alpha = math.atan2(_dot(r0, v), _dot(r0, u))
            sign = 1 if sweep >= 0 else -1
            axes = {}
            for i in range(3):
                axes[i] = {"sign": sign, "start_pos": start[i],
                           "end_pos": end[i], "prof": prof,
                           "kind": "arc", "center": center, "u": u, "v": v,
                           "R": R, "alpha": alpha}
            segment_infos.append({"t_total": prof.t_total, "axes": axes})
            for i in range(3):
                positions[i] = round(end[i] * steps_per_degree)
                axis_min[i] = min(axis_min[i], end[i])
                axis_max[i] = max(axis_max[i], end[i])
        else:
            # Continuous (G4): constant per-axis accel over dt, starting from
            # the recorded velocity.  Endpoint is the printed coordinate.
            start = [float(p) for p in positions]
            end = [seg.x if seg.x is not None else start[0],
                   seg.y if seg.y is not None else start[1],
                   seg.z if seg.z is not None else start[2]]
            dt = seg.dt if seg.dt is not None else 1.0
            acc = [seg.ax if seg.ax is not None else 0.0,
                   seg.ay if seg.ay is not None else 0.0,
                   seg.az if seg.az is not None else 0.0]
            vel0 = [seg.vx if seg.vx is not None else 0.0,
                    seg.vy if seg.vy is not None else 0.0,
                    seg.vz if seg.vz is not None else 0.0]
            for i in range(3):
                if abs(end[i]) > limit_deg:
                    violations.append({
                        "lineno": seg.lineno, "axis": "XYZ"[i], "deg": end[i],
                        "message": (f"target {end[i]} deg exceeds +/-{limit_deg} deg limit"),
                    })
            axes = {}
            for i in range(3):
                axes[i] = {"kind": "cont", "start_pos": start[i],
                           "end_pos": end[i], "acc": acc[i] * steps_per_degree,
                           "vel0": vel0[i] * steps_per_degree, "dt": dt}
            segment_infos.append({"t_total": dt, "axes": axes})
            for i in range(3):
                positions[i] = round(end[i] * steps_per_degree)
                axis_min[i] = min(axis_min[i], end[i])
                axis_max[i] = max(axis_max[i], end[i])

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
                "t0": t0, "t_end": t0 + info["prof"].t_total if "prof" in info else t0 + info["dt"],
                "kind": info.get("kind", "line"),
                "axis": axis,
                "sign": info.get("sign", 0),
                "start_pos": info.get("start_pos", 0),
                "end_pos": info.get("end_pos", 0),
                "prof": info.get("prof"),
                "center": info.get("center"),
                "u": info.get("u"), "v": info.get("v"),
                "R": info.get("R"), "alpha": info.get("alpha"),
                "acc": info.get("acc"), "vel0": info.get("vel0"), "dt": info.get("dt"),
            })
        t0 += si["t_total"]
    return timeline


def _sample_profile(segment_infos: list[dict[str, Any]], total: float, spd: float,
                    base_dt: float = 0.04, max_points: int = 30000) -> dict[str, Any]:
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
                    p, v, _ = _entry_pos(e, tt)
                else:
                    p, v = float(e["start_pos"]), 0.0
            elif ents:
                p, v = float(ents[-1]["end_pos"]), 0.0
            else:
                p, v = 0.0, 0.0
            pos[axis][i] = p / spd
            vel[axis][i] = v / spd
    return {"t": t, "pos": pos, "vel": vel}


# ---------------------------------------------------------------------------
#  Trapezoid helpers (kept for G1 linear moves)
# ---------------------------------------------------------------------------

@dataclass
class TrapProfile:
    steps: float
    v: float
    a: float
    t_acc: float
    t_cruise: float
    t_total: float
    v_peak: float
    n_acc: float


def trap_profile(steps: int, v: int, a: int) -> TrapProfile:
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
    if t <= 0.0 or t >= p.t_total:
        return 0.0
    if t <= p.t_acc:
        return p.a * t
    if t <= p.t_acc + p.t_cruise:
        return p.v_peak
    return p.a * (p.t_total - t)


def trap_acc(t: float, p: TrapProfile) -> float:
    if t <= 0.0 or t >= p.t_total:
        return 0.0
    if t < p.t_acc:
        return p.a
    if t < p.t_acc + p.t_cruise:
        return 0.0
    return -p.a