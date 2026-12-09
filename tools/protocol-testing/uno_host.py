"""ESP32 stand-in. Streams a G-code file to a UNO (emulated or real) over a serial device.

Usage:  python3 uno_host.py /tmp/tokos/uno_tty job.gcode

It numbers and checksums every line, waits for ok before sending the next line (flow control),
and resends on a Resend reply. This is the behaviour the ESP32 printer_interface must have.
"""
from __future__ import annotations

import os
import select
import sys
import time
import tty


def _xor(text: str) -> int:
    value = 0
    for ch in text:
        value ^= ord(ch)
    return value


def frame(n: int, command: str) -> str:
    body = f"N{n} {command}"
    return f"{body}*{_xor(body)}"


class UnoHost:
    def __init__(self, path: str) -> None:
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)
        self._buf = b""
        self.sent: dict[int, str] = {}
        self.next_n = 1
        self.trace: list[str] = []

    def close(self) -> None:
        os.close(self.fd)

    def _readline(self, deadline: float) -> str | None:
        while b"\n" not in self._buf:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            ready, _, _ = select.select([self.fd], [], [], min(left, 0.2))
            if ready:
                self._buf += os.read(self.fd, 4096)
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("ascii", errors="replace").strip()

    def _write(self, text: str) -> None:
        os.write(self.fd, (text + "\n").encode("ascii"))

    def command(self, command: str, ok_timeout_s: float = 600.0) -> list[str]:
        """Send one command and return all lines up to and including its ok."""
        n = self.next_n
        self.sent[n] = command
        self._write(frame(n, command))
        replies: list[str] = []
        resend_from: int | None = None
        deadline = time.monotonic() + ok_timeout_s
        while True:
            line = self._readline(deadline)
            if line is None:
                raise TimeoutError(f"no ok for N{n} {command}")
            replies.append(line)
            self.trace.append(line)
            if line.startswith("Resend:"):
                resend_from = int(line.split(":", 1)[1])
            elif line.startswith("Error:") and "halted" in line:
                raise RuntimeError(line)
            elif line == "ok" or line.startswith("ok "):
                break
        if resend_from is not None:
            for m in range(resend_from, n + 1):
                self._write(frame(m, self.sent[m]))
                while True:
                    line = self._readline(deadline)
                    if line is None:
                        raise TimeoutError(f"no ok after resend of N{m}")
                    replies.append(line)
                    if line == "ok" or line.startswith("ok "):
                        break
        self.next_n = n + 1
        return replies

    def stream(self, lines, ok_timeout_s: float = 600.0) -> int:
        self._write(f"N0 M110 N0*{_xor('N0 M110 N0')}")
        while True:
            reply = self._readline(time.monotonic() + 5.0)
            if reply is None or reply == "ok":
                break
        count = 0
        for raw in lines:
            cmd = raw.split(";", 1)[0].strip()
            if cmd:
                self.command(cmd, ok_timeout_s)
                count += 1
        return count


def main() -> None:
    path, gcode = sys.argv[1], sys.argv[2]
    host = UnoHost(path)
    with open(gcode, "r", encoding="utf-8") as handle:
        sent = host.stream(handle)
    print(f"streamed {sent} lines")
    host.close()


if __name__ == "__main__":
    main()
