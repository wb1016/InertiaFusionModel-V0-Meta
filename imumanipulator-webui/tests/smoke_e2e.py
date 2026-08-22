#!/usr/bin/env python3
"""End-to-end smoke test (no hardware, no browser).

Drives the real app through its REST API with:
  * a fake serial link emulating the Melzi firmware output,
  * the full level→zero→generate→load→start→done pipeline,
  * a live in-process IMU mock TCP server (hello handshake + 300 Hz frames).

Run:  python tests/smoke_e2e.py
"""

import asyncio
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import httpx

from server.app import AppState, create_app
from server.config import Config
from server.executor import DONE


class FakeSerial:
    def __init__(self):
        self.writes = []
        self.closed = False

    def write(self, line):
        self.writes.append(line)

    def close(self):
        self.closed = True


async def imu_mock_server():
    async def handle(reader, writer):
        hello = json.dumps({"hello": "imu-esp32c3", "fw": "smoke", "rate_hz": 300})
        writer.write((hello + "\n").encode())
        await writer.drain()
        t = 0
        try:
            while True:
                await asyncio.sleep(1 / 300)
                t += 1 / 300
                q = [1.0, 0.0, math.sin(t), 0.0]
                frame = {"t_ms": int(t * 1000),
                         "fus": {"A": {"q": q}, "B": {"q": q}}}
                writer.write((json.dumps(frame) + "\n").encode())
                await writer.drain()
        except (ConnectionResetError, BrokenPipeError):
            pass

    return await asyncio.start_server(handle, "127.0.0.1", 0)


async def main():
    import tempfile
    tmp = Path(tempfile.mkdtemp(prefix="imumanip-smoke-"))
    config = Config(path=None)
    config.data["jobs_dir"] = str(tmp / "jobs")

    state = AppState(config)
    app = create_app(state)

    transport = httpx.ASGITransport(app=app)
    client = httpx.AsyncClient(transport=transport, base_url="http://test")

    async with app.router.lifespan_context(app):
        # --- fake serial device: respond to what the app writes ---
        fake = FakeSerial()
        state.link = fake
        state.serial_connected = True
        state.serial_port = "FAKE0"
        state.executor.write_fn = fake.write

        pos = [0, 0, 0]
        responded = 0

        async def device_responder():
            nonlocal responded, pos
            while True:
                while responded < len(fake.writes):
                    line = fake.writes[responded]
                    responded += 1
                    if "M0 E" in line:
                        state._evq.put_nowait("[00:00:01.000]   Motor 0 ENABLED")
                        state._evq.put_nowait("[00:00:01.001]   Motor 2 ENABLED")
                    elif line == "Z*":
                        for m in (0, 1, 2):
                            state._evq.put_nowait(
                                f"[00:00:01.100]   Motor {m} zeroed  (was 0 steps, 0.00deg)")
                    elif line.startswith("G ") or line.startswith("G2") or line.startswith("G3") or line.startswith("G4"):
                        deltas, accel, maxv = {}, 600, 1200
                        if line.startswith("G4"):
                            acc, vel, dt = {}, {}, 0.1
                            for tok in line.split()[1:]:
                                k = tok[0].upper()
                                if k == "A" and len(tok) > 1 and tok[1].upper() in "XYZ":
                                    acc[tok[1].upper()] = float(tok[2:])
                                elif k == "V" and len(tok) > 1 and tok[1].upper() in "XYZ":
                                    vel[tok[1].upper()] = float(tok[2:])
                                elif k == "D":
                                    dt = float(tok[1:])
                            deltas = {ax: round(vel.get(ax, 0) * dt + 0.5 * acc.get(ax, 0) * dt * dt)
                                      for ax in "XYZ"}
                        else:
                            for tok in line.split()[1:]:
                                k = tok[0].upper()
                                if k in "XYZ":
                                    deltas[k] = int(tok[1:])
                                elif k == "A":
                                    accel = int(tok[1:])
                                elif k == "V":
                                    maxv = int(tok[1:])
                        mask = 0
                        for k, d in deltas.items():
                            idx = "XYZ".index(k)
                            pos[idx] += d
                            mask |= 1 << idx
                        state._evq.put_nowait(
                            f"[00:00:05.000]   GROUP-START  mask=0x{mask:x}  "
                            f"accel={accel}  max={maxv}")
                        state._evq.put_nowait(
                            "[00:00:05.001]   GROUP-DONE  (all axes)")
                        state._evq.put_nowait(
                            "[00:00:05.001]   Final positions:  "
                            f"M0={pos[0]} steps  (0.00deg)  "
                            f"M1={pos[1]} steps  (0.00deg)  "
                            f"M2={pos[2]} steps  (0.00deg)")
                await asyncio.sleep(0.01)

        device = asyncio.create_task(device_responder())

        # --- 1. zero workflow ---
        zero_task = asyncio.create_task(client.post("/api/zero"))
        await asyncio.sleep(0.05)
        r = await zero_task
        assert r.status_code == 200, r.text
        assert state.zeroed

        # --- 2. generate + load ---
        r = await client.post("/api/generate", json={
            "max_speed_dps": 120, "max_accel_dpss": 90,
            "max_disp_deg": 60, "duration_s": 5,
            "seg_rate_hz": 10, "seed": 1})
        assert r.status_code == 200, r.text
        name = r.json()["name"]
        r = await client.post("/api/job/load", json={"name": name})
        assert r.status_code == 200, r.text

        # --- 3. start job; the fake device answers every group move ---
        r = await client.post("/api/job/start")
        assert r.status_code == 200, r.text
        t0 = time.monotonic()
        while state.executor.state == "RUNNING" and time.monotonic() - t0 < 15:
            await asyncio.sleep(0.05)
        assert state.executor.state == DONE, \
            f"state={state.executor.state} error={state.executor.error}"

        # --- 4. IMU mock: connect via REST, check handshake + frames ---
        server = await imu_mock_server()
        port = server.sockets[0].getsockname()[1]
        try:
            r = await client.post("/api/imu/connect",
                                  json={"host": "127.0.0.1", "port": port})
            assert r.status_code == 200, r.text
            assert state.imu.connected
            await asyncio.sleep(0.5)
            assert len(state.imu.ring) > 50
            assert state.imu.hello["hello"] == "imu-esp32c3"
            st = (await client.get("/api/state")).json()
            assert st["imu"]["connected"] is True
            r = await client.post("/api/imu/disconnect")
            assert r.status_code == 200
            assert not state.imu.connected
        finally:
            server.close()

        # --- 5. final state ---
        st = (await client.get("/api/state")).json()
        assert st["app_state"] == "DONE", st
        assert st["job"]["done_count"] == st["job"]["segments_total"]

        device.cancel()
        print("SMOKE OK — zero → generate → load → run → done → IMU handshake ✓")

    await client.aclose()


if __name__ == "__main__":
    asyncio.run(main())
