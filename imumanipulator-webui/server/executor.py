"""GCode execution engine.

Firmware realities this module handles (see the project README):

* No per-command ack/flow control → windowed streaming: at most `window`
  outstanding group moves, fed on `GROUP-DONE` completions.
* Firmware moves are relative steps → the executor keeps an *issued* position
  shadow for delta computation, and reconciles a *confirmed* shadow against
  the firmware's `Final positions:` line after every group move.
* No realtime telemetry → accel/speed/displacement are reconstructed from the
  commanded trapezoid profiles at 25 Hz.
* Watchdog: if no completion arrives within the expected time (queue depth
  included) × factor + margin, the job is aborted.
"""

from __future__ import annotations

import asyncio
import inspect
import time
from collections.abc import Awaitable, Callable
from typing import Any

from . import fwproto, gencode
from .config import Config
from .hub import Hub

IDLE = "IDLE"
LOADED = "LOADED"
RUNNING = "RUNNING"
DONE = "DONE"
STOPPED = "STOPPED"
ERROR = "ERROR"

TELEM_TICK_S = 0.04  # 25 Hz

WriteFn = Callable[[str], object | Awaitable[object]]


class Executor:
    def __init__(self, config: Config, hub: Hub,
                 write_fn: WriteFn | None = None,
                 notify: Callable[[], None] | None = None):
        self.config = config
        self.hub = hub
        self.write_fn = write_fn
        self.notify = notify

        self.state = IDLE
        self.error: str | None = None
        self.zeroed = False

        self.job: gencode.Job | None = None
        self.sim: dict[str, Any] | None = None
        self._timeline: list[list[dict[str, Any]]] = [[], [], []]
        self._tl_ptr = [0, 0, 0]

        self.issued = [0, 0, 0]      # steps, advanced when a command is sent
        self.confirmed = [0, 0, 0]   # steps, from firmware Final positions

        self.outstanding: list[dict[str, Any]] = []
        self.peak_outstanding = 0
        self._slot = asyncio.Event()

        self._running = False
        self._feed_done = False
        self._awaiting_final = False
        self._tasks: list[asyncio.Task[Any]] = []
        self.job_start: float | None = None
        self._total = 0
        self._done = 0

    # ------------------------------------------------------------------
    #  Lifecycle
    # ------------------------------------------------------------------

    @property
    def window(self) -> int:
        return int(self.config.data.get("window", 8))

    def snapshot(self) -> dict[str, Any]:
        return {
            "state": self.state,
            "error": self.error,
            "zeroed": self.zeroed,
            "loaded": self.job is not None,
            "name": self.job.name if self.job else None,
            "segments_total": self._total,
            "done_count": self._done,
            "progress": (self._done / self._total) if self._total else 0.0,
            "estimated_duration_s": self.sim["estimated_duration_s"] if self.sim else None,
            "outstanding": len(self.outstanding),
        }

    def reset(self) -> None:
        self._cancel_tasks()
        self.state = IDLE
        self.error = None
        self.zeroed = False
        self.job = None
        self.sim = None
        self._timeline = [[], [], []]
        self.issued = [0, 0, 0]
        self.confirmed = [0, 0, 0]
        self.outstanding = []
        self._running = False
        self._feed_done = False
        self._awaiting_final = False
        self._total = 0
        self._done = 0

    def mark_zeroed(self) -> None:
        """Called after a successful enable+Z* workflow."""
        self.zeroed = True
        self.issued = [0, 0, 0]
        self.confirmed = [0, 0, 0]

    def load(self, job: gencode.Job, sim: dict[str, Any]) -> None:
        self.job = job
        self.sim = sim
        self._timeline = gencode.build_timeline(sim["segment_infos"])
        self._tl_ptr = [0, 0, 0]
        self.state = LOADED
        self.error = None
        self._total = len(job.segments)
        self._done = 0
        self.outstanding = []
        self._awaiting_final = False
        if self.notify:
            self.notify()

    def start(self) -> None:
        if not self.job:
            raise RuntimeError("no job loaded")
        if not self.zeroed:
            raise RuntimeError("not zeroed — level the device and zero first")
        if not self.write_fn:
            raise RuntimeError("no serial link")
        if self.state == RUNNING:
            raise RuntimeError("already running")
        self.state = RUNNING
        self.error = None
        self._running = True
        self._feed_done = False
        self._awaiting_final = False
        self.outstanding = []
        self.peak_outstanding = 0
        self._slot.clear()
        self.job_start = time.monotonic()
        self._tasks = [
            asyncio.create_task(self._feed_loop(), name="exec-feed"),
            asyncio.create_task(self._watchdog_loop(), name="exec-watchdog"),
            asyncio.create_task(self._telem_loop(), name="exec-telem"),
        ]
        self.hub.broadcast("log", {"type": "cmd", "raw": "--- job start ---",
                                   "ts": _now_str()})
        if self.notify:
            self.notify()

    async def stop(self) -> None:
        """Graceful stop: finish the current moves, feed nothing new."""
        if self.state != RUNNING:
            raise RuntimeError("nothing running")
        self._running = False
        self._slot.set()
        self.hub.broadcast("log", {"type": "cmd",
                                   "raw": "--- graceful stop requested ---",
                                   "ts": _now_str()})

    def abort(self, message: str) -> None:
        """Hard abort (e.g. serial link lost)."""
        self._fail(message)

    # ------------------------------------------------------------------
    #  Firmware events
    # ------------------------------------------------------------------

    def on_event(self, ev: dict[str, Any]) -> None:
        if self.state != RUNNING:
            return
        t = ev.get("type")
        if t == "error":
            self._fail(f"device error: {ev.get('message', ev.get('raw'))}")
        elif t == "estop":
            self._fail("device emergency stop")
        elif t == "group_start":
            if not self.outstanding:
                return
            expected = self.outstanding[0]["mask"]
            if ev.get("mask") != expected:
                self._fail(f"GROUP-START mask mismatch: expected 0x{expected:x}, "
                           f"got 0x{ev.get('mask', 0):x} — an axis was rejected")
        elif t == "group_done":
            self._awaiting_final = True
        elif t == "final_positions" and self._awaiting_final:
            if not self.outstanding:
                self._awaiting_final = False
                return
            self._awaiting_final = False
            entry = self.outstanding.pop(0)
            reported = [p["steps"] for p in ev["positions"]]
            self.confirmed = reported
            if reported != entry["expected_pos"]:
                self._fail(f"position mismatch: expected={entry['expected_pos']} "
                           f"reported={reported}")
                return
            self._done += 1
            # On the event loop thread: wake the feed loop directly.
            self._slot.set()
            self._maybe_finish()
            if self.notify:
                self.notify()

    # ------------------------------------------------------------------
    #  Internals
    # ------------------------------------------------------------------

    async def _feed_loop(self) -> None:
        job = self.job
        fn = self.write_fn
        if job is None:
            self._fail("no job loaded")
            return
        if fn is None:
            self._fail("no serial link")
            return
        try:
            i = 0
            n = self._total
            while self._running and i < n:
                while len(self.outstanding) >= self.window and self._running:
                    await self._slot.wait()
                    self._slot.clear()
                if not self._running:
                    break
                seg = job.segments[i]
                built = self._build_command(seg)
                i += 1
                if built is None:
                    # All deltas zero — nothing to send.
                    self._done += 1
                    continue
                line, exp_t, mask = built
                self.outstanding.append({"expected_t": exp_t, "mask": mask,
                                         "sent_at": time.monotonic(),
                                         "expected_pos": list(self.issued)})
                self.peak_outstanding = max(self.peak_outstanding,
                                            len(self.outstanding))
                try:
                    res = fn(line)
                    if inspect.isawaitable(res):
                        await res
                except Exception as e:
                    self._fail(f"link write failed: {e}")
                    return
                self.hub.broadcast("log", {"type": "cmd", "raw": line,
                                           "ts": _now_str()})
                if self.notify:
                    self.notify()
            self._feed_done = True
            self._maybe_finish()
        except asyncio.CancelledError:
            raise
        except Exception as e:
            self._fail(f"feed loop: {e}")

    def _build_command(self, seg: gencode.Segment) -> tuple[str, float, int] | None:
        job = self.job
        if job is None:
            raise RuntimeError("no job loaded")
        spd = self.config.steps_per_degree
        limit = self.config.limit_steps
        deltas: dict[int, int] = {}
        for idx, deg in ((0, seg.x), (1, seg.y), (2, seg.z)):
            if deg is None:
                continue
            target = round(deg * spd)
            if abs(target) > limit:
                raise RuntimeError(f"segment line {seg.lineno}: "
                                   f"target {deg}° exceeds ±{self.config.data['limit_deg']}°")
            d = target - self.issued[idx]
            if d != 0:
                deltas[idx] = d
        if not deltas:
            return None
        v_steps = int(gencode.clamp(
            round((seg.f_dps if seg.f_dps is not None else job.max_speed_dps) * spd),
            fwproto.FIRMWARE_MIN_SPEED, fwproto.FIRMWARE_MAX_SPEED_STEPS_S))
        a_steps = int(gencode.clamp(
            round((seg.a_dpss if seg.a_dpss is not None else job.max_accel_dpss) * spd),
            fwproto.FIRMWARE_MIN_ACCEL, 1_000_000))
        mask = sum(1 << idx for idx in deltas)
        line = fwproto.cmd_group_move(deltas.get(0, 0), deltas.get(1, 0),
                                      deltas.get(2, 0), a_steps, v_steps)
        exp_t = max(gencode.trap_profile(abs(d), v_steps, a_steps).t_total
                    for d in deltas.values())
        for idx, d in deltas.items():
            self.issued[idx] += d
        return line, exp_t, mask

    async def _watchdog_loop(self) -> None:
        cfg = self.config.data.get("watchdog", {})
        factor = float(cfg.get("factor", 1.5))
        margin = float(cfg.get("margin_s", 3.0))
        while True:
            await asyncio.sleep(0.2)
            if not self.outstanding:
                continue
            # The device executes queued commands sequentially, so the oldest
            # command may be delayed by everything queued behind it.
            total = sum(e["expected_t"] for e in self.outstanding)
            age = time.monotonic() - self.outstanding[0]["sent_at"]
            if age > total * factor + margin:
                self._fail(f"watchdog: no completion in {age:.1f}s "
                           f"(expected ≤ {total * factor + margin:.1f}s)")
                return

    async def _telem_loop(self) -> None:
        next_t = time.monotonic()
        while self.state == RUNNING:
            next_t += TELEM_TICK_S
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))
            self._emit_telem(time.monotonic() - (self.job_start or 0.0))
        # One final sample so the charts end at the final pose.
        self._emit_telem(time.monotonic() - (self.job_start or 0.0))

    def _emit_telem(self, job_t: float) -> None:
        spd = self.config.steps_per_degree
        pos = [0.0, 0.0, 0.0]
        vel = [0.0, 0.0, 0.0]
        acc = [0.0, 0.0, 0.0]
        for axis in range(3):
            ents = self._timeline[axis]
            while self._tl_ptr[axis] < len(ents) and ents[self._tl_ptr[axis]]["t_end"] < job_t:
                self._tl_ptr[axis] += 1
            if self._tl_ptr[axis] < len(ents):
                e = ents[self._tl_ptr[axis]]
                if job_t >= e["t0"]:
                    el = job_t - e["t0"]
                    p = e["start_steps"] + e["sign"] * gencode.trap_pos(el, e["prof"])
                    v = e["sign"] * gencode.trap_vel(el, e["prof"])
                    a = e["sign"] * gencode.trap_acc(el, e["prof"])
                else:
                    p, v, a = float(e["start_steps"]), 0.0, 0.0
            elif ents:
                p, v, a = float(ents[-1]["end_steps"]), 0.0, 0.0
            else:
                p, v, a = 0.0, 0.0, 0.0
            pos[axis] = p / spd
            vel[axis] = v / spd
            acc[axis] = a / spd
        self.hub.broadcast("telem", {"t": round(job_t, 3), "pos": pos,
                                     "vel": vel, "acc": acc})

    def _maybe_finish(self) -> None:
        if self._feed_done and not self.outstanding:
            self._finish(DONE if self._running else STOPPED)

    def _finish(self, state: str) -> None:
        self.state = state
        self._running = False
        for t in self._tasks:
            t.cancel()
        if state == DONE and self.config.data.get("disable_on_complete"):
            self.hub.broadcast("log", {"type": "cmd",
                                       "raw": "--- job complete, disabling motors ---",
                                       "ts": _now_str()})
            if self.write_fn:
                asyncio.get_running_loop().create_task(self._safe_write("M0 D; M2 D"))
        else:
            self.hub.broadcast("log", {"type": "cmd",
                                       "raw": f"--- job finished ({state.lower()}) ---",
                                       "ts": _now_str()})
        if self.notify:
            self.notify()

    async def _safe_write(self, line: str) -> None:
        fn = self.write_fn
        if fn is None:
            return
        try:
            res = fn(line)
            if inspect.isawaitable(res):
                await res
        except Exception as e:
            self.hub.broadcast("log", {"type": "error",
                                       "raw": f"write failed: {e}",
                                       "ts": _now_str()})

    def _fail(self, message: str) -> None:
        if self.state == ERROR:
            return
        self.state = ERROR
        self.error = message
        self._running = False
        cur = asyncio.current_task()
        for t in self._tasks:
            if t is not cur:
                t.cancel()
        self.hub.broadcast("log", {"type": "error",
                                   "raw": f"JOB ERROR: {message}",
                                   "ts": _now_str()})
        if self.notify:
            self.notify()

    def _cancel_tasks(self) -> None:
        for t in self._tasks:
            t.cancel()
        self._tasks = []


def _now_str() -> str:
    now = time.time()
    ms = int((now - int(now)) * 1000)
    return time.strftime("%H:%M:%S", time.localtime(now)) + f".{ms:03d}"
