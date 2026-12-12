# ESP32 to ESP32-CAM link (assumed, version 0)

Status: ASSUMED. The physical link (UART or other) is still open (decision D10). Only the frame format is fixed here.

## Frame

| Field | Size | Meaning |
|-|-|-|
| SOF | 1 byte | Always 0xA5 |
| LEN | 2 bytes, little endian | Length of PAYLOAD |
| TYPE | 1 byte | See the table below |
| SEQ | 1 byte | Counter per sender |
| PAYLOAD | LEN bytes | Depends on TYPE |
| CRC16 | 2 bytes, little endian | CRC16 CCITT over TYPE, SEQ and PAYLOAD |

A receiver resynchronises on the next 0xA5 after a bad CRC. It never acts on a frame with a bad CRC.

## Types

| TYPE | Name | Direction | Payload |
|-|-|-|-|
| 0x01 | HELLO | camera to main | firmware version and capabilities |
| 0x02 | SET_REFERENCE | main to camera | layer count, mask width, mask height, confirm_frames, packed 1 bit masks |
| 0x03 | LAYER_UPDATE | main to camera | layer index and Z in hundredths of a millimetre |
| 0x04 | START_WATCH | main to camera | job number |
| 0x05 | STOP_WATCH | main to camera | none |
| 0x10 | DETECTION | camera to main | shape code (S, M or U), confidence 0 to 100, layer index, defect category |
| 0x11 | CAM_STATUS | camera to main | link health, frame rate, last error |
| 0x7F | ERROR | both | error code |

## Rules

1. The camera never commands an actuator. It only reports. The ESP32 may request a controlled pause or cancel from the UNO.
2. A DETECTION of M is sent only after `confirm_frames` frames in a row agree, so one noisy frame cannot stop a print.
3. If the camera cannot judge (dark, blocked, no reference) it sends U, never S.
4. The reference masks are made by the server when the job is validated and are sent by the ESP32 before START_WATCH.
5. If the link is silent for the camera timeout, the ESP32 clears CAM_LINK_OK and the shape result becomes U.
