"""Exposes the emulator as a serial device so the ESP32 host build opens it like the real UART."""
from __future__ import annotations

import os
import pty
import tty


class PtyBridge:
    def __init__(self, emulator, link_path: str = "/tmp/tokos/uno_tty") -> None:
        self.emulator = emulator
        self.link_path = link_path
        self._master, self._slave = pty.openpty()
        tty.setraw(self._slave)
        os.set_blocking(self._master, False)
        os.makedirs(os.path.dirname(link_path), exist_ok=True)
        if os.path.lexists(link_path):
            os.remove(link_path)
        os.symlink(os.ttyname(self._slave), link_path)
        self._buf = b""

    def poll(self, now: float) -> None:
        try:
            data = os.read(self._master, 4096)
        except (BlockingIOError, OSError):
            data = b""
        self._buf += data
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            self.emulator.feed(line.decode("ascii", errors="replace"))
        self.emulator.tick(now)
        for reply in self.emulator.drain():
            try:
                os.write(self._master, (reply + "\n").encode("ascii", errors="replace"))
            except (BlockingIOError, OSError):
                pass

    def close(self) -> None:
        for fd in (self._master, self._slave):
            try:
                os.close(fd)
            except OSError:
                pass
        if os.path.lexists(self.link_path):
            os.remove(self.link_path)
