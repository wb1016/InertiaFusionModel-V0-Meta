"""WebSocket broadcast hub with per-client queues.

`broadcast(type, payload)` is called from the event loop only (serial pump,
executor, IMU client); each client drains its own queue so one slow browser
cannot stall the others.
"""

from __future__ import annotations

import asyncio
from typing import Any


class Hub:
    def __init__(self):
        self._clients: dict[Any, asyncio.Queue[dict[str, Any]]] = {}

    async def register(self, ws: Any) -> asyncio.Task[None]:
        q: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=1000)
        self._clients[ws] = q
        return asyncio.create_task(self._sender(ws, q), name="ws-sender")

    async def unregister(self, ws: Any, task: asyncio.Task[None]) -> None:
        self._clients.pop(ws, None)
        task.cancel()

    async def _sender(self, ws: Any, q: asyncio.Queue[dict[str, Any]]) -> None:
        try:
            while True:
                msg = await q.get()
                await ws.send_json(msg)
        except Exception:
            pass
        finally:
            self._clients.pop(ws, None)

    def broadcast(self, type_: str, payload: Any) -> None:
        msg = {"type": type_, "payload": payload}
        for q in list(self._clients.values()):
            try:
                q.put_nowait(msg)
            except asyncio.QueueFull:
                pass  # a chart client that lags just loses samples

    @property
    def client_count(self) -> int:
        return len(self._clients)
