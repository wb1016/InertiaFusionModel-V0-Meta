"""IMUManipulator Web UI — FastAPI backend.

Bridges the browser UI to the Melzi firmware (USB CDC) and the ESP32-C3 IMU
stream (TCP).  All hardware-touching code lives here; the browser only sees
REST + a WebSocket feed (state / log / telem / imu).
"""

from __future__ import annotations

import asyncio
import re
import time
from collections.abc import Callable
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

import serial as pyserial  # pyright: ignore
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect  # pyright: ignore
from fastapi.staticfiles import StaticFiles  # pyright: ignore
from pydantic import BaseModel

from . import executor as exec_mod
from . import fwproto, gencode, serial_link
from .config import ROOT, Config
from .executor import Executor
from .hub import Hub
from .imu_tcp import ImuClient

WEB_DIR = ROOT / "web"

LINK_LOST = object()


# ---------------------------------------------------------------------------
#  Request models
# ---------------------------------------------------------------------------

class SerialConnectReq(BaseModel):
    port: str


class GenerateReq(BaseModel):
    max_speed_dps: float = 120.0
    max_accel_dpss: float = 90.0
    max_disp_deg: float = 60.0
    duration_s: float = 60.0
    seg_rate_hz: float = 0.5
    seed: int = 1


class ConfigReq(BaseModel):
    disable_on_complete: bool | None = None


class JobLoadReq(BaseModel):
    name: str


class JobUploadReq(BaseModel):
    name: str
    content: str


class ImuConnectReq(BaseModel):
    host: str | None = None
    port: int | None = None
    auto: bool = False


class ImuControlReq(BaseModel):
    action: str   # "rec_start" | "rec_stop" | "mode_dual" | "mode_single"
    marker: str = ""


# ---------------------------------------------------------------------------
#  Application state
# ---------------------------------------------------------------------------

class AppState:
    def __init__(self, config: Config):
        self.config = config
        self.hub = Hub()
        self.executor = Executor(config, self.hub, write_fn=None,
                                 notify=self.broadcast_state)
        self.imu = ImuClient(self.hub, config)

        self.serial_connected = False
        self.serial_port: str | None = None
        self.discovering = False
        self.zeroed = False

        self.link: serial_link.SerialLink | None = None
        self._evq: asyncio.Queue[str | object] = asyncio.Queue()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._bg_tasks: list[asyncio.Task[Any]] = []

        self._banner_seen = False
        self._status_seen = False
        self._zero_enabled: set[int] = set()
        self._zero_zeroed: set[int] = set()
        self._last_positions: list[dict[str, Any]] = []   # from last '?' query
        self._polling_status = False
        self._poll_results: dict[int, dict[str, Any]] = {}
        self._log_buf: list[dict[str, Any]] = []
        self._log_buf_max = 400

    # ----------------------------------------------------------------
    #  Lifecycle
    # ----------------------------------------------------------------

    def start_background(self) -> None:
        self._loop = asyncio.get_running_loop()
        self._bg_tasks.append(asyncio.create_task(self._event_loop(), name="serial-pump"))

    async def shutdown(self) -> None:
        for t in self._bg_tasks:
            t.cancel()
        await self._disconnect_serial()
        await self.imu.disconnect()

    # ----------------------------------------------------------------
    #  Serial plumbing
    # ----------------------------------------------------------------

    def _on_serial_line(self, line: str) -> None:
        if self._loop:
            try:
                self._loop.call_soon_threadsafe(self._evq.put_nowait, line)
            except RuntimeError:
                pass

    def _on_serial_lost(self) -> None:
        if self._loop:
            try:
                self._loop.call_soon_threadsafe(self._evq.put_nowait, LINK_LOST)
            except RuntimeError:
                pass

    async def _event_loop(self) -> None:
        while True:
            item = await self._evq.get()
            if item is LINK_LOST:
                await self._handle_link_lost()
                continue
            if not isinstance(item, str):
                continue
            line = item
            ev = fwproto.parse_line(line)
            self._log_buf.append(ev)
            if len(self._log_buf) > self._log_buf_max:
                del self._log_buf[:len(self._log_buf) - self._log_buf_max]
            self.hub.broadcast("log", {
                "type": ev["type"], "raw": line,
                "ts": ev["ts_ms"] is not None and f"{ev['ts_ms']}" or "",
                "device_ts_ms": ev["ts_ms"],
            })
            if ev["type"] == "banner":
                self._banner_seen = True
            elif ev["type"] == "status_begin":
                self._status_seen = True
            self.executor.on_event(ev)
            self._handle_zero_events(ev)

    def _handle_zero_events(self, ev: dict[str, Any]) -> None:
        t = ev.get("type")
        if t == "motor_enabled":
            self._zero_enabled.add(ev["motor"])
        elif t == "motor_zeroed":
            self._zero_zeroed.add(ev["motor"])
        elif t == "motor_state" and self._polling_status:
            self._poll_results[ev["motor"]] = {
                "steps": ev["pos_steps"], "deg": ev["pos_deg"],
                "moving": ev["moving"],
            }

    async def _handle_link_lost(self) -> None:
        if not self.serial_connected:
            return
        self.serial_connected = False
        self.serial_port = None
        self.link = None
        self.zeroed = False
        if self.executor.state == exec_mod.RUNNING:
            self.executor.abort("serial link lost — device may still be executing "
                                "queued moves; use the circuit breaker if needed")
        else:
            self.executor.reset()
        self._log({"type": "error", "raw": "SERIAL LINK LOST"})
        self.broadcast_state()

    def _log(self, payload: dict[str, Any]) -> None:
        payload.setdefault("ts", _now_str())
        self._log_buf.append(payload)
        self.hub.broadcast("log", payload)

    # ----------------------------------------------------------------
    #  Serial endpoints
    # ----------------------------------------------------------------

    async def serial_discover(self) -> str | None:
        if self.serial_connected:
            raise HTTPException(409, "already connected")
        self.discovering = True
        self.broadcast_state()
        try:
            cfg = self.config.data["serial"]
            port = await serial_link.auto_discover(
                cfg["baud"], cfg["handshake_timeout_s"],
                cfg["handshake_attempt_interval_s"])
            self._log({"type": "cmd",
                       "raw": f"auto-discovery: {port or 'no device found'}"})
            return port
        finally:
            self.discovering = False
            self.broadcast_state()

    async def serial_connect(self, port: str) -> None:
        if self.serial_connected:
            raise HTTPException(409, "already connected")
        baud = self.config.data["serial"]["baud"]
        link = serial_link.SerialLink(on_line=self._on_serial_line,
                                      on_lost=self._on_serial_lost, baud=baud)
        try:
            await asyncio.to_thread(link.open, port)
        except (pyserial.SerialException, OSError) as e:
            raise HTTPException(400, f"cannot open {port}: {e}")
        self.link = link
        self._banner_seen = False
        self._status_seen = False
        try:
            await asyncio.to_thread(link.write, "?\n")
        except (pyserial.SerialException, OSError) as e:
            await asyncio.to_thread(link.close)
            self.link = None
            raise HTTPException(400, f"cannot write to {port}: {e}")
        # Wait for banner or STATUS reply (handshake).
        deadline = time.monotonic() + 3.0
        while not (self._banner_seen or self._status_seen):
            if time.monotonic() > deadline:
                await asyncio.to_thread(link.close)
                self.link = None
                raise HTTPException(408, f"{port} did not answer the handshake")
            await asyncio.sleep(0.05)
        self.serial_connected = True
        self.serial_port = port
        self.executor.write_fn = link.write
        self._log({"type": "cmd", "raw": f"serial connected: {port}"})
        self.broadcast_state()

    async def serial_disconnect(self) -> None:
        await self._disconnect_serial()
        self.broadcast_state()

    async def _disconnect_serial(self) -> None:
        if self.link:
            link, self.link = self.link, None
            await asyncio.to_thread(link.close)
        self.serial_connected = False
        self.serial_port = None
        self.zeroed = False
        self.executor.write_fn = None

    # ----------------------------------------------------------------
    #  Zero workflow: enable all steppers, then Z*
    # ----------------------------------------------------------------

    async def query_status(self) -> dict[str, Any]:
        """Send `?` to the firmware and return each motor's reported position.

        The `?` reply is a STATUS block of `M<n>: ... pos=<steps> steps
        (x.xxdeg)` lines.  We capture those `motor_state` events that arrive
        right after the query.
        """
        if not self.serial_connected or not self.link:
            raise HTTPException(409, "serial not connected")
        self._polling_status = True
        self._poll_results = {}
        link = self.link
        try:
            await asyncio.to_thread(link.write, "?")
            deadline = time.monotonic() + 1.5
            while len(self._poll_results) < 3 and time.monotonic() < deadline:
                await asyncio.sleep(0.05)
        finally:
            self._polling_status = False
        # order by motor index
        return {"positions": [self._poll_results.get(i, {"steps": None, "deg": None,
                                                         "moving": None})
                               for i in range(3)]}

    async def do_zero(self) -> None:
        if not self.serial_connected or not self.link:
            raise HTTPException(409, "serial not connected")
        if self.executor.state == exec_mod.RUNNING:
            raise HTTPException(409, "job is running")
        self._zero_enabled = set()
        self._zero_zeroed = set()
        link = self.link
        try:
            # M0 E also powers M1 (shared enable pin); M2 E powers Z.
            await asyncio.to_thread(link.write, "M0 E; M2 E")
            await self._wait_zero(lambda: {0, 2} <= self._zero_enabled,
                                  3.0, "motors did not enable")
            await asyncio.to_thread(link.write, "Z*")
            await self._wait_zero(lambda: {0, 1, 2} <= self._zero_zeroed,
                                  3.0, "zero was not confirmed by the device")
        except (pyserial.SerialException, OSError) as e:
            raise HTTPException(502, f"serial write failed: {e}")
        self.zeroed = True
        self.executor.mark_zeroed()
        self._log({"type": "cmd",
                   "raw": "all axes enabled and zeroed (0° home set)"})
        self.broadcast_state()

    async def _wait_zero(self, predicate: Callable[[], bool],
                         timeout_s: float, fail_msg: str) -> None:
        deadline = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() > deadline:
                raise HTTPException(408, fail_msg)
            await asyncio.sleep(0.05)

    # ----------------------------------------------------------------
    #  Job endpoints
    # ----------------------------------------------------------------

    def generate_job(self, req: GenerateReq) -> dict[str, Any]:
        cfg = self.config
        if not (1.0 <= req.max_speed_dps <= 750.0):
            raise HTTPException(422, "max_speed_dps must be within 1..750 deg/s")
        if not (1.0 <= req.max_accel_dpss <= 10000.0):
            raise HTTPException(422, "max_accel_dpss must be within 1..10000 deg/s^2")
        if not (1.0 <= req.max_disp_deg <= cfg.data["limit_deg"]):
            raise HTTPException(422,
                                f"max_disp_deg must be within 1..{cfg.data['limit_deg']} deg")
        if not (1.0 <= req.duration_s <= 86400.0):
            raise HTTPException(422, "duration_s must be within 1..86400 s")
        if not (0.01 <= req.seg_rate_hz <= 10.0):
            raise HTTPException(422, "seg_rate_hz must be within 0.01..10 Hz")
        params = gencode.GenParams(max_speed_dps=req.max_speed_dps,
                                   max_accel_dpss=req.max_accel_dpss,
                                   max_disp_deg=req.max_disp_deg,
                                   duration_s=req.duration_s,
                                   seg_rate_hz=req.seg_rate_hz,
                                   seed=req.seed)
        try:
            text, summary = gencode.generate(params, cfg.steps_per_degree,
                                             cfg.data["limit_deg"])
        except ValueError as e:
            raise HTTPException(422, str(e))
        jobs_dir = cfg.jobs_dir
        jobs_dir.mkdir(parents=True, exist_ok=True)
        name = f"job_{time.strftime('%Y%m%d_%H%M%S')}.gcode"
        path = jobs_dir / name
        path.write_text(text, encoding="utf-8")
        sim = gencode.simulate(gencode.parse_gcode(text, name),
                               cfg.steps_per_degree, cfg.data["limit_deg"])
        self._log({"type": "cmd",
                   "raw": (f"generated {name}: {summary['segments']} arc segments, "
                           f"est {summary['estimated_duration_s']} s")})
        return {"name": name, "summary": summary, "sim": _sim_public(sim)}
        jobs_dir = cfg.jobs_dir
        jobs_dir.mkdir(parents=True, exist_ok=True)
        name = f"job_{time.strftime('%Y%m%d_%H%M%S')}.gcode"
        path = jobs_dir / name
        path.write_text(text, encoding="utf-8")
        sim = gencode.simulate(gencode.parse_gcode(text, name),
                               cfg.steps_per_degree, cfg.data["limit_deg"])
        self._log({"type": "cmd",
                   "raw": (f"generated {name}: {summary['segments']} segments, "
                           f"est {summary['estimated_duration_s']} s")})
        return {"name": name, "summary": summary, "sim": _sim_public(sim)}

    def list_jobs(self) -> list[dict[str, Any]]:
        jobs_dir = self.config.jobs_dir
        if not jobs_dir.exists():
            return []
        out = []
        for p in sorted(jobs_dir.glob("*.gcode"), key=lambda p: p.stat().st_mtime,
                        reverse=True):
            st = p.stat()
            out.append({"name": p.name, "size": st.st_size,
                        "mtime": time.strftime("%Y-%m-%d %H:%M:%S",
                                               time.localtime(st.st_mtime))})
        return out

    def _resolve_job_path(self, name: str) -> Path:
        if not re.fullmatch(r"[\w.\-]+\.gcode", name):
            raise HTTPException(400, "invalid job name")
        path = (self.config.jobs_dir / name).resolve()
        jobs_root = self.config.jobs_dir.resolve()
        if not str(path).startswith(str(jobs_root)):
            raise HTTPException(400, "invalid job name")
        return path

    def load_job(self, name: str) -> dict[str, Any]:
        path = self._resolve_job_path(name)
        if not path.exists():
            raise HTTPException(404, f"job {name!r} not found")
        text = path.read_text(encoding="utf-8")
        try:
            job = gencode.parse_gcode(text, name)
        except gencode.GCodeError as e:
            raise HTTPException(422, str(e))
        cfg = self.config
        if abs(job.steps_per_degree - cfg.steps_per_degree) > 0.01:
            self._log({"type": "error",
                       "raw": (f"WARNING: {name} uses steps_per_degree="
                               f"{job.steps_per_degree}, config has "
                               f"{cfg.steps_per_degree}")})
        sim = gencode.simulate(job, cfg.steps_per_degree, cfg.data["limit_deg"])
        if not sim["ok"]:
            raise HTTPException(422, "job violates travel limits: " +
                                "; ".join(v["message"] for v in sim["violations"]))
        self.executor.load(job, sim)
        self._log({"type": "cmd",
                   "raw": (f"loaded {name}: {sim['move_segments']} moves, "
                           f"est {sim['estimated_duration_s']} s")})
        self.broadcast_state()
        return {"name": name, "summary": _sim_public(sim)}

    def upload_job(self, req: JobUploadReq) -> dict[str, Any]:
        name = req.name.strip()
        if not name.endswith(".gcode") or not re.fullmatch(r"[\w.\-]+", name):
            raise HTTPException(400, "invalid job name (use *.gcode, no paths)")
        jobs_dir = self.config.jobs_dir
        jobs_dir.mkdir(parents=True, exist_ok=True)
        (jobs_dir / name).write_text(req.content, encoding="utf-8")
        return self.load_job(name)

    def job_start(self) -> None:
        if not self.serial_connected:
            raise HTTPException(409, "serial not connected")
        if not self.zeroed:
            raise HTTPException(409, "device not zeroed — level with the jig "
                                     "and press Enable & Zero")
        try:
            self.executor.start()
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        self.broadcast_state()

    async def job_stop(self) -> None:
        try:
            await self.executor.stop()
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        self.broadcast_state()

    # ----------------------------------------------------------------
    #  IMU endpoints
    # ----------------------------------------------------------------

    async def imu_connect(self, req: ImuConnectReq) -> dict[str, Any]:
        if req.auto:
            try:
                await self.imu.auto_connect()
            except RuntimeError as e:
                raise HTTPException(502, str(e))
        else:
            if not req.host:
                raise HTTPException(422, "host required (or use auto)")
            port = req.port or int(self.config.data["imu"]["port"])
            try:
                await self.imu.connect(req.host, port)
            except RuntimeError as e:
                raise HTTPException(502, str(e))
        self.broadcast_state()
        return self.imu.snapshot()

    async def imu_disconnect(self) -> None:
        await self.imu.disconnect()
        self.broadcast_state()

    async def imu_control(self, req: ImuControlReq) -> dict[str, Any]:
        if not self.imu.connected:
            raise HTTPException(409, "IMU not connected")
        try:
            await self.imu.send_control(req.action, req.marker)
        except RuntimeError as e:
            raise HTTPException(502, str(e))
        return {"ok": True, "action": req.action, "marker": req.marker}

    # ----------------------------------------------------------------
    #  State
    # ----------------------------------------------------------------

    def broadcast_state(self) -> None:
        self.hub.broadcast("state", self.state_snapshot())

    def update_config(self, req: ConfigReq) -> dict[str, Any]:
        if req.disable_on_complete is not None:
            self.config.data["disable_on_complete"] = req.disable_on_complete
        self.config.save()
        self.broadcast_state()
        return {"disable_on_complete": self.config.data["disable_on_complete"]}

    def state_snapshot(self) -> dict[str, Any]:
        ex = self.executor
        if ex.state == exec_mod.RUNNING:
            app_state = "RUNNING"
        elif ex.state == exec_mod.ERROR:
            app_state = "ERROR"
        elif ex.state == exec_mod.DONE:
            app_state = "DONE"
        elif ex.state == exec_mod.STOPPED:
            app_state = "STOPPED"
        elif ex.state == exec_mod.LOADED:
            app_state = "READY" if self.zeroed and self.serial_connected else "JOB LOADED"
        elif self.zeroed and self.serial_connected:
            app_state = "READY"
        elif self.serial_connected:
            app_state = "CONNECTED"
        else:
            app_state = "DISCONNECTED"
        return {
            "app_state": app_state,
            "serial": {"connected": self.serial_connected,
                       "port": self.serial_port,
                       "discovering": self.discovering},
            "imu": self.imu.snapshot(),
            "zeroed": self.zeroed,
            "job": ex.snapshot(),
            "config": {
                "steps_per_degree": self.config.steps_per_degree,
                "limit_deg": self.config.data["limit_deg"],
                "disable_on_complete": self.config.data.get("disable_on_complete", True),
                "generator": self.config.data["generator"],
            },
        }


def _sim_public(sim: dict[str, Any]) -> dict[str, Any]:
    return {k: v for k, v in sim.items() if k != "segment_infos"}


def _now_str() -> str:
    now = time.time()
    ms = int((now - int(now)) * 1000)
    return time.strftime("%H:%M:%S", time.localtime(now)) + f".{ms:03d}"


# ---------------------------------------------------------------------------
#  App factory & routes
# ---------------------------------------------------------------------------

def create_app(state: AppState) -> FastAPI:
    @asynccontextmanager
    async def lifespan(app: FastAPI):
        state.start_background()
        yield
        await state.shutdown()

    app = FastAPI(title="IMUManipulator Web UI", lifespan=lifespan)

    # ---- serial ----
    @app.get("/api/ports")
    async def api_ports():
        return {"ports": serial_link.list_serial_ports()}

    @app.post("/api/serial/discover")
    async def api_discover():
        port = await state.serial_discover()
        if not port:
            raise HTTPException(404, "no device found — is the USB cable connected?")
        return {"port": port}

    @app.post("/api/serial/connect")
    async def api_connect(req: SerialConnectReq):
        await state.serial_connect(req.port)
        return {"connected": True, "port": req.port}

    @app.post("/api/serial/disconnect")
    async def api_disconnect():
        await state.serial_disconnect()
        return {"connected": False}

    @app.get("/api/status")
    async def api_status():
        """Query the firmware for each motor's actual reported position."""
        return await state.query_status()

    @app.post("/api/config")
    async def api_config(req: ConfigReq):
        return state.update_config(req)

    # ---- zero ----
    @app.post("/api/zero")
    async def api_zero():
        await state.do_zero()
        return {"zeroed": True}

    # ---- jobs ----
    @app.post("/api/generate")
    async def api_generate(req: GenerateReq):
        return state.generate_job(req)

    @app.get("/api/jobs")
    async def api_jobs():
        return {"jobs": state.list_jobs()}

    @app.post("/api/job/load")
    async def api_load(req: JobLoadReq):
        return state.load_job(req.name)

    @app.post("/api/job/upload")
    async def api_upload(req: JobUploadReq):
        return state.upload_job(req)

    @app.post("/api/job/start")
    async def api_start():
        state.job_start()
        return {"started": True}

    @app.post("/api/job/stop")
    async def api_stop():
        await state.job_stop()
        return {"stopping": True}

    # ---- imu ----
    @app.post("/api/imu/connect")
    async def api_imu_connect(req: ImuConnectReq):
        return await state.imu_connect(req)

    @app.post("/api/imu/disconnect")
    async def api_imu_disconnect():
        await state.imu_disconnect()
        return {"connected": False}

    @app.post("/api/imu/control")
    async def api_imu_control(req: ImuControlReq):
        return await state.imu_control(req)

    # ---- state ----
    @app.get("/api/state")
    async def api_state():
        return state.state_snapshot()

    # ---- websocket ----
    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        sender = await state.hub.register(ws)
        try:
            for ev in state._log_buf:
                await ws.send_json({"type": "log", "payload": {
                    "type": ev.get("type", "other"), "raw": ev.get("raw", ev.get("text", "")),
                    "ts": ev.get("ts", ""), "device_ts_ms": ev.get("ts_ms"),
                }})
            await ws.send_json({"type": "state", "payload": state.state_snapshot()})
            while True:
                await ws.receive_text()  # browser->server messages are ignored
        except WebSocketDisconnect:
            pass
        finally:
            await state.hub.unregister(ws, sender)

    app.mount("/", StaticFiles(directory=str(WEB_DIR), html=True), name="static")
    return app


# ---------------------------------------------------------------------------
#  Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    import uvicorn  # pyright: ignore
    config = Config()
    state = AppState(config)
    app = create_app(state)
    host = config.data["server"]["host"]
    port = int(config.data["server"]["port"])
    print(f"IMUManipulator Web UI → http://{host}:{port}")
    uvicorn.run(app, host=host, port=port)


app = None


if __name__ == "__main__":
    main()
