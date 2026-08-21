# Coordinated Arc-Motion Architecture — Plan

> **Status:** Design proposal, replacing the per-axis (sine/step) motion model.
> No code yet. Decisions marked **[DECISION]** are open and need your sign-off.

---

## 1. Why the current design is wrong

The manipulator firmware and generator treat each motor as an independent
single-axis actuator:

- The generator emits one axis at a time (`sine sweep`, `step sequence`),
  cycling X → Y → Z. Motors activate sequentially, never together.
- The firmware `G X Y Z` *does* start axes together, but each axis gets its
  **own independent trapezoidal ramp**. The composite path is a "pointing dog"
  that finishes each axis at a different time — not a coordinated curve.

That is fine for exercising one driver at a time, but it is the wrong motion
model for a benchmark whose whole purpose is to **rotate an IMU through known
coupled 3-axis trajectories**. Coupled motion is exactly what the sensor-fusion
algorithms (VQF / NN) need to be stress-tested against.

---

## 2. New model in one paragraph

Generate the job as a sequence of **coordinated 3-axis arc segments**. Each
segment is a smooth circular arc in the manipulator's 3-axis configuration
space; the firmware interpolates all three motors together along that arc at a
single feedrate. Everything that is *not* user-specified (per-segment radius,
sweep, direction, speed, accel) is randomized. This mirrors a real 3D-printer
pipeline, except the primitive is an **arc** rather than a linear `G1` move.

---

## 3. Coordinate system

The manipulator is a 3-axis gimbal. Its configuration is the joint-angle vector

```
θ = (θx, θy, θz)        each in degrees, ±limit_deg
```

A "pose" is a point on that 3-torus. An arc segment is a circular arc in this
joint space, described in **polar terms**:

- a **center** `C = (cx, cy, cz)` in joint degrees, or equivalently
- a **radius** `R`, a **rotation axis** `n`, and a **sweep angle** `Δφ`.

**[DECISION]** Start with arcs defined *directly in joint space* (no inverse
kinematics). Mapping an SO(3) orientation arc to a gimbal requires IK and
hits gimbal-lock singularities — that is a later refinement, not v1.

The joint-space arc already produces coupled, multi-axis motion with a single
well-defined feedrate, which is the immediate goal.

---

## 4. GCode dialect (native arcs, not tessellated)

Keep the existing header/`@` metadata and sync-marker lines. Add two arc
commands alongside the existing linear `G1`:

```
G1 X<deg> Y<deg> Z<deg> F<°/s> A<°/s²>      linear point-to-point (kept)
G2 X<deg> Y<deg> Z<deg> I<deg> J<deg> K<deg> F<°/s> A<°/s²>   clockwise arc
G3 ... same args ...                                          counter-clockwise arc
```

- `X Y Z` = arc endpoint in joint degrees (absolute, relative to zero pose).
- `I J K` = center offset from the current position in joint degrees.
- `F` = **path feedrate** in °/s (arc-length speed in joint space), the single
  coordinated speed for all three axes.
- `A` = per-segment accel ceiling in °/s² (lets each segment ramp differently).

The host converts absolute degrees → firmware-relative steps as it does today;
`F`/`A` are converted to steps/s and steps/s² using `steps_per_degree`.

The firmware also still accepts the existing `M<n> E/D/S`, `Z*`, `?`, `!`
primitives — enable/zero/status are unchanged.

---

## 5. Randomization rules

**User-defined (fixed per job, from the UI / `config.json`):**

| Parameter | Meaning |
|---|---|
| `max_speed_dps` | job-wide feedrate ceiling |
| `max_accel_dpss` | job-wide accel ceiling |
| `seg_rate_hz` | arc-segment cadence (segments per second) |
| `duration_s` | total job length |
| `seed` | RNG seed (deterministic replay) |

**Randomized per segment (drawn from an RNG seeded by `seed`):**

- arc **radius** `R` (within a configured `[min, max]` degree range)
- arc **sweep** `Δφ` (magnitude and sign)
- **rotation axis / plane** — which axes participate (e.g. a random unit axis
  `n`, or a random subset `{X,Y}`, `{X,Z}`, `{Y,Z}`, `{X,Y,Z}`)
- per-segment **feedrate** `F` (≤ job-wide max)
- per-segment **accel** `A` (≤ job-wide max)
- **direction** (CW vs CCW, i.e. sign of sweep)

Each segment is drawn independently, but the generator maintains continuity:
the start of each arc is the endpoint of the previous one (a continuous
random-walk of arcs), so the resulting path is a smooth-ish connected curve
rather than isolated jumps.

---

## 6. Firmware change — coordinated interpolator

This is the real cost. The current per-axis `motorMoveStart` / `motorStep`
independent-trapezoid logic is replaced with a small coordinated motion engine:

1. **Path-level feedrate planner.** For each segment, compute the arc length
   `L` in joint space; run a trapezoidal (or S-curve) ramp on `L` using the
   segment's `A` and `F`. Ramping happens on the *path*, not per axis.

2. **Single-timer DDA / Bresenham stepping.** As the path parameter advances,
   evaluate the arc equation to get each axis's instantaneous joint angle,
   convert to steps, and pulse an axis whenever it crosses its next step
   boundary. All three axes are driven from the same master timer so the
   motion is truly coordinated.

3. **Queue + look-ahead.** Consecutive segments blend their accel/decel across
   boundaries so the tool does not stop between arcs (no full-stop "dog leg").

The output event vocabulary stays backward-compatible (`EXEC:`, `START M<n>`,
`DONE M<n>`, `GROUP-DONE`, `Final positions:`), so the executor's
completion-driven windowing and position reconciliation keep working with only
minor changes (it must now reconcile after *arc* completion).

**Trade-off to acknowledge:** this is effectively a miniature GRBL/Marlin. It is
more code than the current stepper, but it is the *simpler conceptual model*
because one feedrate + one arc replaces three independent ramps. It is the only
part of the system that must live on the ATmega1284P with its 16 KB RAM /
128 KB flash budget — the generator stays on the desktop.

---

## 7. Data contract (who produces what)

```
Desktop generator ──► .gcode (arc commands + @metadata + sync_marker)
        │
        ▼
Desktop executor ──► firmware (windowed streaming, position reconciliation)
        │
        ▼
ATmega1284P firmware ──► coordinated arc interpolation ──► 3 stepper drivers
        │
        └──► STATUS: / EXEC: / GROUP-DONE / Final positions: ──► executor
```

- **Generator** (host, `gencode.py`): random arc sequence, validation, sim.
- **Executor** (host, `executor.py`): pacing, watchdog, position shadow.
- **Firmware** (`imumanipulator.ino`): the coordinated interpolator.
- **UI** (`web/`): preview arc paths (commanded profile), same REST/WS shape.

The IMU / FusionHost TCP path and sync-marker scheme are **unchanged**.

---

## 8. Phased rollout

1. **Dialect + generator (host only).** Define arc parsing, a joint-space arc
   generator with the randomization rules, and validation/simulation. No
   firmware change; testable in isolation.
2. **Firmware interpolator.** Coordinated path ramp + DDA stepping + look-ahead.
3. **Executor integration.** Windowed streaming + `Final positions:` reconcile
   against arc endpoints.
4. **UI.** Arc preview + per-job randomization controls (replace the current
   sine/step pattern selector with the new segment knobs).
5. **Validation.** Unit tests for arc math, e2e smoke with a fake coordinated
   firmware, and a live bench sweep.

---

## 9. Open decisions (need your input)

1. **Joint-space vs SO(3) arcs** — v1 proposes joint-space (no IK). Confirm.
2. **Arc representation** — center + radius (`I/J/K`) vs axis + sweep. The
   dialect above uses `I/J/K`; axis+sweep is more "polar" but less GCode-idiomatic.
3. **Ramp shape** — trapezoidal (simpler) vs S-curve/jerk-limited (smoother,
   more firmware math).
4. **Corner blending** — hard-stop between segments vs look-ahead blend.
