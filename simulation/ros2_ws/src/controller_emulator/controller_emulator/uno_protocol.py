"""Line framing for the ESP32 to UNO link. Matches contracts/protocols/esp32-uno/uno-line-protocol.md."""
from __future__ import annotations

from dataclasses import dataclass


def xor_checksum(text: str) -> int:
    value = 0
    for ch in text:
        value ^= ord(ch)
    return value


def frame(line_no: int, command: str) -> str:
    """Build a numbered, checksummed line without the trailing newline."""
    body = f"N{line_no} {command}"
    return f"{body}*{xor_checksum(body)}"


@dataclass(frozen=True)
class ParsedLine:
    line_no: int | None
    command: str
    checksum_ok: bool | None  # None means no checksum was present


def parse_line(raw: str) -> ParsedLine:
    text = raw.rstrip("\r\n")
    if ";" in text:
        text = text.split(";", 1)[0]
    checksum_ok = None
    body = text
    if "*" in text:
        body, _, tail = text.rpartition("*")
        tail = tail.strip()
        checksum_ok = tail.isdigit() and int(tail) == xor_checksum(body)
    line_no = None
    command = body.strip()
    if command[:1] in ("N", "n") and len(command) > 1 and command[1].isdigit():
        head, _, rest = command.partition(" ")
        try:
            line_no = int(head[1:])
            command = rest.strip()
        except ValueError:
            pass
    return ParsedLine(line_no, command, checksum_ok)
