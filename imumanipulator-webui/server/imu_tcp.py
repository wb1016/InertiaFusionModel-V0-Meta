"""ESP32-C3 IMU TCP client (contract in the project README).

The device runs a TCP server (default port 8888).  On connect it sends a
hello frame which the client validates within a timeout:

    {"hello":"imu-esp32c3","fw":"<version>","rate_hz":200}

After that, newline-delimited JSON frames stream at the advertised rate.
Each frame carries two fusion outputs (`fus.A`, `fus.B`) plus a `diag`
object with battery, INA219 readings, ping, mode, and recording state.
Single-fusion mode also streams `imu_raw` frames at ~50 Hz.

The client can also send control messages over the same TCP connection
to start/stop P4 SD recording with a sync marker.
"""

from __future__ import annotations

import asyncio
import json
import math
import socket
import time
from collections import deque
from typing import Any

from .config import Config
from .hub import Hub

RING_LEN = 12000   # ~40 s at 300 Hz
PUSH_INTERVAL_S = 0.02  # browser charts get ≤ 50 Hz


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def quat_to_euler(w: float, x: float, y: float, z: float) -> list[float]:
    """Quaternion → ZYX Euler angles (roll, pitch, yaw) in degrees."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(clamp(sinp, -1.0, 1.0))

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


class ImuClient:
    def __init__(self, hub: Hub, config: Config):
        self.hub = hub
        self.cfg = config.data["imu"]
        self.wanted = False
        self.connected = False
        self.host: str | None = None
        self.port: int | None = None
        self.hello: dict[str, Any] | None = None
        self.rate_hz = int(self.cfg.get("rate_hz", 300))
        self.mode = "unknown"        # "dual" | "single"
        self.recording = False

        self.reader: asyncio.StreamReader | None = None
        self.writer: asyncio.StreamWriter | None = None
        self._task: asyncio.Task[None] | None = None
        self._last_target: tuple[str, int] = ("", int(self.cfg.get("port", 8888)))

        self.ring: deque[tuple[int, list[float] | None, list[float] | None]] = deque(maxlen=RING_LEN)
        self._last_push = 0.0
        # Most recent diag values (refreshed on every fusion frame).
        self.last_diag: dict[str, Any] = {
            "bat_mv": 0, "ina_v_mv": 0, "ina_i_ua": 0, "ina_p_mw": 0,
            "ping_ms": 0,
        }

    def snapshot(self) -> dict[str, Any]:
        return {"connected": self.connected, "host": self.host,
                "port": self.port, "hello": self.hello, "rate_hz": self.rate_hz,
                "mode": self.mode, "recording": self.recording,
                "diag": dict(self.last_diag)}

    # ------------------------------------------------------------------

    async def connect(self, host: str, port: int) -> None:
        await self.disconnect()
        try:
            reader, writer = await asyncio.wait_for(
                asyncio.open_connection(host, port), timeout=5.0)
        except Exception as e:
            raise RuntimeError(f"cannot connect to {host}:{port}: {e}") from e
        try:
            hello_line = await asyncio.wait_for(
                reader.readline(), timeout=float(self.cfg.get("hello_timeout_s", 5.0)))
        except asyncio.TimeoutError:
            writer.close()
            raise RuntimeError(f"{host}:{port} sent no hello frame (timeout)")
        try:
            hello = json.loads(hello_line.decode("utf-8", "replace"))
        except (ValueError, UnicodeDecodeError):
            writer.close()
            raise RuntimeError(f"{host}:{port} hello frame is not valid JSON")
        if "hello" not in hello:
            writer.close()
            raise RuntimeError(f"{host}:{port} hello frame missing 'hello' field")
        self.reader, self.writer = reader, writer
        self.hello = hello
        self.rate_hz = int(hello.get("rate_hz", self.rate_hz))
        self.host, self.port = host, port
        self._last_target = (host, port)
        self.connected = True
        self.wanted = True
        self._task = asyncio.create_task(self._read_loop(), name="imu-read")
        self.hub.broadcast("log", {"type": "imu",
                                   "raw": f"IMU connected {host}:{port} "
                                          f"(fw={hello.get('fw', '?')}, "
                                          f"{self.rate_hz} Hz)",
                                   "ts": _now_str()})

    async def auto_connect(self) -> str:
        candidates: list[str] = []
        manual = self.cfg.get("manual_host")
        if manual:
            candidates.append(manual)
        candidates.extend(self.cfg.get("hosts", []))
        candidates.append(self.cfg.get("mdns_name", "imumanipulator-imu.local"))
        port = int(self.cfg.get("port", 8888))
        errors = []
        for host in candidates:
            host = (host or "").strip()
            if not host:
                continue
            resolved = await self._resolve(host, port)
            if not resolved:
                continue
            try:
                await self.connect(host, port)
                return host
            except RuntimeError as e:
                errors.append(str(e))
        raise RuntimeError("no IMU device answered the handshake" +
                           (f" — {errors[-1]}" if errors else ""))

    async def disconnect(self) -> None:
        self.wanted = False
        if self._task:
            self._task.cancel()
            self._task = None
        if self.writer:
            try:
                self.writer.close()
            except Exception:
                pass
            try:
                await self.writer.wait_closed()
            except Exception:
                pass
        self.reader = self.writer = None
        self.connected = False
        self.host = self.port = None
        self.hello = None
        self.mode = "unknown"
        self.recording = False

    # ------------------------------------------------------------------

    async def send_control(self, action: str, marker: str = "") -> None:
        """Send a control message to the device. Raises if not connected."""
        if not self.writer:
            raise RuntimeError("IMU not connected")
        msg = {"type": "control", "action": action, "marker": marker}
        line = (json.dumps(msg) + "\n").encode("utf-8")
        self.writer.write(line)
        try:
            await self.writer.drain()
        except (ConnectionError, OSError) as e:
            raise RuntimeError(f"control send failed: {e}") from e

    # ------------------------------------------------------------------

    @staticmethod
    async def _resolve(host: str, port: int) -> bool:
        try:
            await asyncio.get_running_loop().getaddrinfo(host, port)
            return True
        except socket.gaierror:
            return False

    async def _read_loop(self) -> None:
        try:
            while self.wanted and self.reader is not None:
                line = await self.reader.readline()
                if not line:
                    break
                self._on_frame(line)
        except (asyncio.CancelledError, ConnectionError, OSError):
            pass
        except Exception:
            pass
        finally:
            self._cleanup()
            if self.wanted:
                host, port = self._last_target
                self.hub.broadcast("log", {"type": "imu",
                                           "raw": f"IMU link lost, retrying {host}:{port}…",
                                           "ts": _now_str()})
                await asyncio.sleep(2.0)
                if self.wanted:
                    asyncio.create_task(self._retry(host, port))

    async def _retry(self, host: str, port: int) -> None:
        try:
            await self.connect(host, port)
        except RuntimeError:
            if self.wanted:
                await asyncio.sleep(3.0)
                if self.wanted:
                    asyncio.create_task(self._retry(host, port))

    def _cleanup(self) -> None:
        self.connected = False
        self.host = self.port = None
        self.hello = None
        self.reader = self.writer = None

    def _on_frame(self, line: bytes) -> None:
        try:
            f = json.loads(line.decode("utf-8", "replace"))
        except (ValueError, UnicodeDecodeError):
            return

        # IMU-raw frames (single-mode downsampled stream).
        if "imu_raw" in f:
            raw = f["imu_raw"]
            a = raw.get("a", [0, 0, 0])
            g = raw.get("g", [0, 0, 0])
            temp_cdeg = int(raw.get("temp_cdeg", 0))
            t_us = int(f.get("t_us", 0))
            qa = f.get("fus", {}).get("A", {}).get("q")
            euler_a = quat_to_euler(*qa) if qa and len(qa) == 4 else None
            # Treat this as a fusion-frame substitute for chart purposes.
            self.ring.append((t_us // 1000, euler_a, None))
            self.hub.broadcast("imu_raw", {"t_us": t_us, "a": a, "g": g,
                                          "temp_cdeg": temp_cdeg,
                                          "eulerA": euler_a})
            return

        fus = f.get("fus", {})
        euler_a = self._euler(fus.get("A"), f, "q1", "e1")
        euler_b = self._euler(fus.get("B"), f, "q2", "e2")
        t_ms = f.get("t_ms", int(time.monotonic() * 1000))
        self.ring.append((t_ms, euler_a, euler_b))

        # Update diag (battery, INA219, ping) and state.
        diag = f.get("diag", {}) or {}
        for key in ("bat_mv", "ina_v_mv", "ina_i_ua", "ina_p_mw", "ping_ms"):
            if key in diag:
                self.last_diag[key] = diag[key]
        if "mode" in f:
            self.mode = f["mode"]
        if "recording" in f:
            new_state = bool(f["recording"])
            if new_state != self.recording:
                self.hub.broadcast("log", {
                    "type": "imu",
                    "raw": f"IMU recording: {'started' if new_state else 'stopped'}",
                    "ts": _now_str(),
                })
            self.recording = new_state

        now = time.monotonic()
        if now - self._last_push >= PUSH_INTERVAL_S and euler_a is not None:
            self._last_push = now
            self.hub.broadcast("imu", {
                "t_ms": t_ms,
                "eulerA": euler_a,
                "eulerB": euler_b,
                "diag": dict(self.last_diag),
            })

    @staticmethod
    def _euler(slot: dict[str, Any] | None, f: dict[str, Any], qkey: str, ekey: str) -> list[float] | None:
        if slot:
            if "q" in slot and len(slot["q"]) == 4:
                return quat_to_euler(*slot["q"])
            if "e" in slot and len(slot["e"]) == 3:
                return list(slot["e"])
        if qkey in f and len(f[qkey]) == 4:
            return quat_to_euler(*f[qkey])
        if ekey in f and len(f[ekey]) == 3:
            return list(f[ekey])
        return None


def _now_str() -> str:
    now = time.time()
    ms = int((now - int(now)) * 1000)
    return time.strftime("%H:%M:%S", time.localtime(now)) + f".{ms:03d}"
