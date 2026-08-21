"""Executor tests with a fake serial link and synthetic firmware events."""

import asyncio
import time

import pytest

from server import gencode
from server.config import Config
from server.executor import DONE, ERROR, RUNNING, STOPPED, Executor
from server.hub import Hub

JOB_TEXT = """\
; @steps_per_degree=8.8889
; @limit_deg=90
; @max_speed_dps=120
; @max_accel_dpss=90
G1 X10.0 F60 A45
G1 X-10.0 F60 A45
G1 Y20.0 Z-5.0 F60 A45
"""


def make_job_text(n_segments):
    lines = ["; @steps_per_degree=8.8889", "; @limit_deg=90",
             "; @max_speed_dps=120", "; @max_accel_dpss=90"]
    for i in range(n_segments):
        deg = (i % 6 + 1) * 10.0
        lines.append(f"G1 X{deg if i % 2 == 0 else -deg} F60 A45")
    return "\n".join(lines) + "\n"


class FakeLink:
    def __init__(self):
        self.writes = []

    def write(self, line):
        self.writes.append(line)


def make_executor(config=None, write_fn=None):
    config = config or Config(path=None)
    hub = Hub()
    link = FakeLink()
    ex = Executor(config, hub, write_fn=write_fn or link.write)
    return ex, link, hub


def expected_final_steps(job, spd):
    pos = [0, 0, 0]
    for seg in job.segments:
        for idx, deg in ((0, seg.x), (1, seg.y), (2, seg.z)):
            if deg is not None:
                pos[idx] = round(deg * spd)
    return pos


async def wait_until(pred, timeout=5.0, msg="timeout"):
    t0 = time.monotonic()
    while not pred():
        if time.monotonic() - t0 > timeout:
            raise AssertionError(msg)
        await asyncio.sleep(0.01)


def run(coro):
    asyncio.run(coro)


# ---------------------------------------------------------------------------

def test_full_run_completes_and_reconciles():
    async def body():
        ex, link, hub = make_executor()
        job = gencode.parse_gcode(JOB_TEXT, "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        assert sim["ok"]
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()

        pos = [0, 0, 0]
        responded = 0

        async def responder():
            nonlocal responded
            while ex.state == RUNNING:
                while responded < len(link.writes):
                    line = link.writes[responded]
                    responded += 1
                    if not line.startswith("G "):
                        continue
                    deltas = {}
                    for tok in line.split()[1:]:
                        k = tok[0].upper()
                        if k in "XYZ":
                            deltas[k] = int(tok[1:])
                    mask = 0
                    for k, d in deltas.items():
                        idx = "XYZ".index(k)
                        pos[idx] += d
                        mask |= 1 << idx
                    ex.on_event({"type": "group_start", "mask": mask})
                    ex.on_event({"type": "group_done"})
                    ex.on_event({"type": "final_positions", "positions": [
                        {"motor": 0, "steps": pos[0], "deg": 0.0},
                        {"motor": 1, "steps": pos[1], "deg": 0.0},
                        {"motor": 2, "steps": pos[2], "deg": 0.0},
                    ]})
                await asyncio.sleep(0.005)

        task = asyncio.create_task(responder())
        await wait_until(lambda: ex.state in (DONE, ERROR), msg=ex.error)
        task.cancel()
        assert ex.state == DONE, ex.error
        assert ex.confirmed == ex.issued
        assert ex.confirmed == expected_final_steps(job, ex.config.steps_per_degree)
        assert ex.snapshot()["done_count"] == len(job.segments)
        assert ex.peak_outstanding <= ex.window
        # Motors disabled at end.
        await wait_until(lambda: any(w.startswith("M0 D") for w in link.writes),
                         timeout=2.0, msg="disable not sent")

    run(body())


def test_position_mismatch_fails_job():
    async def body():
        ex, link, hub = make_executor()
        job = gencode.parse_gcode(JOB_TEXT, "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()

        pos = [0, 0, 0]
        responded = 0
        lie = True

        async def responder():
            nonlocal responded, lie
            while ex.state == RUNNING:
                while responded < len(link.writes):
                    line = link.writes[responded]
                    responded += 1
                    if not line.startswith("G "):
                        continue
                    deltas = {}
                    for tok in line.split()[1:]:
                        k = tok[0].upper()
                        if k in "XYZ":
                            deltas[k] = int(tok[1:])
                    mask = 0
                    for k, d in deltas.items():
                        idx = "XYZ".index(k)
                        pos[idx] += d
                        mask |= 1 << idx
                    ex.on_event({"type": "group_start", "mask": mask})
                    ex.on_event({"type": "group_done"})
                    bad = [p + (5 if i == 0 and lie else 0)
                           for i, p in enumerate(pos)]
                    lie = False
                    ex.on_event({"type": "final_positions", "positions": [
                        {"motor": 0, "steps": bad[0], "deg": 0.0},
                        {"motor": 1, "steps": bad[1], "deg": 0.0},
                        {"motor": 2, "steps": bad[2], "deg": 0.0},
                    ]})
                await asyncio.sleep(0.005)

        task = asyncio.create_task(responder())
        await wait_until(lambda: ex.state == ERROR, msg="expected ERROR")
        task.cancel()
        assert "mismatch" in ex.error

    run(body())


def test_watchdog_fires_when_device_silent():
    async def body():
        config = Config(path=None)
        config.data["watchdog"] = {"factor": 0.01, "margin": 0.05}
        ex, link, hub = make_executor(config=config)
        job = gencode.parse_gcode(make_job_text(30), "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()
        await wait_until(lambda: ex.state == ERROR, msg="expected watchdog ERROR")
        assert "watchdog" in ex.error
        assert ex.state == ERROR

    run(body())


def test_group_mask_mismatch_fails_job():
    async def body():
        ex, link, hub = make_executor()
        # First segment must move several axes for the mask check to bite.
        text = ("G1 X10.0 Y20.0 Z-5.0 F60 A45\n"
                "G1 X-10.0 F60 A45\n")
        job = gencode.parse_gcode(text, "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()
        await wait_until(lambda: len(link.writes) >= 1, msg="no command sent")
        assert link.writes[0].startswith("G X") and "Y" in link.writes[0]
        # Claim the firmware only started axis 0 even though we sent X+Y+Z.
        ex.on_event({"type": "group_start", "mask": 0x1})
        await wait_until(lambda: ex.state == ERROR, msg="expected ERROR")
        assert "mask mismatch" in ex.error

    run(body())


def test_window_bounded_under_burst():
    async def body():
        ex, link, hub = make_executor()
        job = gencode.parse_gcode(make_job_text(60), "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()
        # Feed loop must never exceed the window, even with no responses.
        await wait_until(lambda: len(link.writes) >= ex.window,
                         msg="feed loop stalled")
        await asyncio.sleep(0.1)
        assert ex.peak_outstanding <= ex.window
        assert len(link.writes) == ex.window

    run(body())


def test_graceful_stop_finishes_current_moves():
    async def body():
        config = Config(path=None)
        config.data["watchdog"] = {"factor": 1000.0, "margin": 1000.0}
        config.data["disable_on_complete"] = False
        ex, link, hub = make_executor(config=config)
        job = gencode.parse_gcode(make_job_text(30), "t.gcode")
        sim = gencode.simulate(job, ex.config.steps_per_degree,
                               ex.config.data["limit_deg"])
        ex.mark_zeroed()
        ex.load(job, sim)
        ex.start()

        await wait_until(lambda: len(link.writes) >= ex.window,
                         msg="no commands sent")
        await ex.stop()
        assert ex.state == RUNNING  # draining
        # Respond to everything the device received.
        pos = [0, 0, 0]
        for line in link.writes:
            if not line.startswith("G "):
                continue
            deltas = {}
            for tok in line.split()[1:]:
                k = tok[0].upper()
                if k in "XYZ":
                    deltas[k] = int(tok[1:])
            mask = 0
            for k, d in deltas.items():
                idx = "XYZ".index(k)
                pos[idx] += d
                mask |= 1 << idx
            ex.on_event({"type": "group_start", "mask": mask})
            ex.on_event({"type": "group_done"})
            ex.on_event({"type": "final_positions", "positions": [
                {"motor": 0, "steps": pos[0], "deg": 0.0},
                {"motor": 1, "steps": pos[1], "deg": 0.0},
                {"motor": 2, "steps": pos[2], "deg": 0.0},
            ]})
        await wait_until(lambda: ex.state == STOPPED, msg="expected STOPPED")
        assert ex.snapshot()["done_count"] < len(job.segments)

    run(body())


def test_start_requires_zeroed():
    ex, link, hub = make_executor()
    job = gencode.parse_gcode(JOB_TEXT, "t.gcode")
    sim = gencode.simulate(job, ex.config.steps_per_degree,
                           ex.config.data["limit_deg"])
    ex.load(job, sim)
    with pytest.raises(RuntimeError, match="zero"):
        ex.start()
