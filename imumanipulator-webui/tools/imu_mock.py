#!/usr/bin/env python3
"""Synthetic IMU TCP server for developing the Web UI without ESP32 firmware.

Emulates the contract in the project README: TCP server, hello frame on
connect, then newline-delimited JSON at 300 Hz with two fusion outputs (A
and B) as quaternions.  B is A plus a small bias/noise so the dual-fusion
overlay in the UI has something to show.

Usage:  python tools/imu_mock.py [port]   (default 8888)
"""

import asyncio
import json
import math
import random
import sys
import time

RATE_HZ = 300


def euler_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def attitude(t: float, algo: str) -> list[float]:
    roll = 10.0 * math.sin(2 * math.pi * 0.20 * t)
    pitch = 20.0 * math.sin(2 * math.pi * 0.31 * t)
    yaw = 30.0 * math.sin(2 * math.pi * 0.50 * t)
    if algo == "B":
        roll += 0.4 + 0.15 * math.sin(13.0 * t)
        pitch += -0.3 + 0.15 * math.cos(11.0 * t)
        yaw += 0.5 + 0.2 * math.sin(9.0 * t)
    return [roll, pitch, yaw]


async def handle(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    peer = writer.get_extra_info("peername")
    print(f"[mock] client connected: {peer}")
    hello = {"hello": "imu-esp32c3", "fw": "mock-0.1.0", "rate_hz": RATE_HZ}
    writer.write((json.dumps(hello) + "\n").encode())
    await writer.drain()

    rng = random.Random(42)
    t0 = time.monotonic()
    next_t = t0
    try:
        while True:
            next_t += 1.0 / RATE_HZ
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))
            t = next_t - t0
            ra, pa, ya = attitude(t, "A")
            rb, pb, yb = attitude(t, "B")
            frame = {
                "t_ms": int(t * 1000),
                "fus": {
                    "A": {"q": euler_to_quat(ra, pa, ya)},
                    "B": {"q": euler_to_quat(rb, pb, yb)},
                },
                "imu": {
                    "ax": 0.0 + rng.gauss(0, 0.01),
                    "ay": 0.0 + rng.gauss(0, 0.01),
                    "az": 9.81 + rng.gauss(0, 0.01),
                    "gx": rng.gauss(0, 0.002),
                    "gy": rng.gauss(0, 0.002),
                    "gz": rng.gauss(0, 0.002),
                },
            }
            writer.write((json.dumps(frame) + "\n").encode())
            await writer.drain()
    except (ConnectionResetError, BrokenPipeError):
        pass
    finally:
        print(f"[mock] client disconnected: {peer}")
        try:
            writer.close()
        except Exception:
            pass


async def main(port: int) -> None:
    server = await asyncio.start_server(handle, "0.0.0.0", port)
    print(f"[mock] IMU mock server listening on 0.0.0.0:{port} ({RATE_HZ} Hz)")
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8888
    try:
        asyncio.run(main(port))
    except KeyboardInterrupt:
        pass
