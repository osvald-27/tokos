# ESP32 to UNO line protocol (assumed, version 0)

Status: ASSUMED. The real UNO firmware has not been reviewed yet (decision D01).
The simulator implements exactly this text. When the real firmware is read,
change this file first, then the emulator, then the ESP32 `printer_interface`.

## Framing

| Item | Rule |
|-|-|
| Line | ASCII, ends with newline |
| Numbered line | `N<line> <command>*<checksum>` |
| Checksum | XOR of every character before the `*`, written in decimal |
| Comment | Text after `;` is ignored |

## Replies

| Situation | Reply |
|-|-|
| Command accepted | `ok` |
| Temperature query `M105` | `ok T:<hotend> /<target> B:<bed> /<target> @:<duty> B@:<duty>` |
| Position query `M114` | `X:<x> Y:<y> Z:<z> E:<e>` then `ok` |
| Capability query `M115` | `FIRMWARE_NAME:...` then lines `Cap:<NAME>:<0 or 1>` then `ok` |
| Bad checksum | `Error:checksum mismatch, Last Line: <n>` then `Resend: <n+1>` then `ok` |
| Wrong line number | `Error:Line Number is not Last Line Number+1, Last Line: <n>` then `Resend: <n+1>` then `ok` |
| Line number without checksum | `Error:No Checksum with line number, Last Line: <n>` then `Resend: <n+1>` then `ok` |
| Unknown command | `echo:Unknown command: "<text>"` then `ok` |
| Long wait (`M109`, `M190`, `G28`, `M400`) | `ok` is withheld. Keep alive lines are sent about once per second. |
| Halted | `Error:Printer halted. kill() called!` for every command except `M999` |

## Flow control

- The host sends one line and waits for `ok` before sending the next.
- The UNO keeps a small receive queue (default 4 lines). A line sent when the queue is full is dropped and reported as `Error:RX overflow, line dropped`.
- The planner holds a limited number of moves (default 8). When it is full, the `ok` for the next move is withheld until a slot frees.

## Commands implemented by the emulator

`G0 G1 G28 G90 G91 G92 M104 M105 M106 M107 M109 M110 M112 M114 M115 M140 M190 M400 M410 M84 M999`

| Command | Meaning |
|-|-|
| `M112` | Emergency halt. Handled immediately, ahead of the receive queue. |
| `M410` | Quick stop. Clears the planner and the current move. Used as the cancel request. |
| `M999` | Clears the halted state. If the fault is still present the halt returns. |

## Capabilities reported by `M115`

`LINE_NUMBERS`, `CHECKSUM`, `TEMP_REPORT`, `POS_REPORT`, `CANCEL`, and `PLANNER_DEPTH:<n>` (an extension, not standard).
The ESP32 reads these at H_CHECK. A missing capability turns the matching feature off and the matching Level to U.
