"""USB CDC serial link to the Melzi board, with handshake auto-discovery.

Opening a port may reset the MCU (DTR), so discovery is handshake-driven:
send `?` repeatedly and accept the first port that answers with a `STATUS:`
block (or prints the boot banner).
"""

from __future__ import annotations

import asyncio
import threading
import time
from collections.abc import Callable

import serial  # pyright: ignore
from serial.tools import list_ports  # pyright: ignore


def list_serial_ports() -> list[dict[str, str]]:
    """Enumerate serial ports as {device, description} dicts."""
    return [{"device": p.device, "description": p.description or ""}
            for p in list_ports.comports()]


class SerialLink:
    """Threaded line reader over pyserial.

    `on_line(str)` is invoked from the reader thread for every received line;
    `on_lost()` is invoked (also from the thread) if the port dies.
    The caller is responsible for marshalling into its event loop.
    """

    def __init__(self, on_line: Callable[[str], None],
                 on_lost: Callable[[], None],
                 baud: int = 115200):
        self.on_line = on_line
        self.on_lost = on_lost
        self.baud = baud
        self.ser: serial.Serial | None = None
        self.port: str | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lost_reported = False

    def open(self, port: str) -> None:
        """Open the port and start the reader thread (blocking)."""
        self.ser = serial.Serial(port, self.baud, timeout=0.2)
        self.port = port
        self._stop.clear()
        self._lost_reported = False
        self._thread = threading.Thread(target=self._reader, daemon=True,
                                        name=f"serial-{port}")
        self._thread.start()

    def write(self, line: str) -> None:
        """Write one command line (terminator added). Blocking."""
        if not self.ser or not self.ser.is_open:
            raise serial.SerialException("port not open")
        data = (line.rstrip("\r\n") + "\n").encode("utf-8")
        self.ser.write(data)
        self.ser.flush()

    def close(self) -> None:
        self._stop.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        self.ser = None
        self.port = None

    # ------------------------------------------------------------------

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set() and self.ser and self.ser.is_open:
            try:
                chunk = self.ser.read(512)
            except Exception:
                chunk = None
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._emit(line)
            elif chunk is None or not self.ser.is_open:
                break
        if not self._stop.is_set():
            self._report_lost()

    def _emit(self, line: bytes) -> None:
        text = line.decode("utf-8", "replace").strip()
        if text:
            try:
                self.on_line(text)
            except Exception:
                pass  # never let a consumer exception kill the reader

    def _report_lost(self) -> None:
        if self._lost_reported:
            return
        self._lost_reported = True
        try:
            self.on_lost()
        except Exception:
            pass


async def try_handshake(port: str, baud: int, timeout_s: float,
                        attempt_interval_s: float) -> bool:
    """Open `port` and handshake: returns True if it answers `?`.

    A `STATUS:` reply block or the boot banner counts as a valid answer.
    """
    ser = await asyncio.to_thread(serial.Serial, port, baud, timeout=0.1)
    try:
        deadline = time.monotonic() + timeout_s
        buf = ""
        sent_first = False
        while time.monotonic() < deadline:
            if not sent_first:
                await asyncio.to_thread(ser.write, b"?\n")
                sent_first = True
            chunk = await asyncio.to_thread(ser.read, 512)
            if chunk:
                buf += chunk.decode("utf-8", "replace")
                if "\n" in buf:
                    lines = buf.splitlines()
                    for line in lines:
                        s = line.strip()
                        if "STATUS:" in s or "IMUManipulator" in s:
                            return True
                    buf = lines[-1] if lines else ""
            await asyncio.sleep(attempt_interval_s)
        return False
    except serial.SerialException:
        return False
    finally:
        await asyncio.to_thread(ser.close)


async def auto_discover(baud: int, timeout_s: float,
                        attempt_interval_s: float) -> str | None:
    """Try every serial port in turn; return the first that handshakes."""
    for info in list_serial_ports():
        port = info["device"]
        try:
            if await try_handshake(port, baud, timeout_s, attempt_interval_s):
                return port
        except (serial.SerialException, OSError):
            continue
    return None
