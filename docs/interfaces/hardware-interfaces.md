# Hardware interfaces: UNO, ESP32 and the laptop

## What is connected to what

    Laptop (Gazebo, ROS 2, server)
       |  USB cable: power, uploading, and the plant link at 9600 baud
       v
    Arduino UNO
       |  two wires and a shared ground: software serial at 9600 baud
       v
    ESP32 DevKit V1 (its own USB cable to the laptop: power and uploading only)
       |  Wi-Fi to the phone hotspot
       v
    Phone hotspot  <->  Laptop server  <->  other devices on the same hotspot

The ESP32-CAM is not fitted. See contracts/protocols/esp32-vision/camera-not-fitted.md.

## Why the UNO talks to the ESP32 on pins 10 and 11

The UNO has one hardware serial port and it is shared with the USB cable. The USB cable is used for the plant link and for uploading sketches. So the ESP32 link uses two ordinary pins with the SoftwareSerial library. As a bonus the sketch can be uploaded while the ESP32 stays wired.

9600 baud is chosen because SoftwareSerial on a UNO is not reliable at high speeds. Telemetry lines are short and sent a few times per second, so this speed is enough.

## Wiring: UNO and ESP32

| From | To | Note |
|-|-|-|
| UNO pin 11 (sends to the ESP32) | ESP32 GPIO16 (UART2 receive) | The UNO sends 5 volt signals and the ESP32 accepts 3.3 volt. Use a divider: 1k ohm from UNO pin 11 to GPIO16, and 2k ohm from GPIO16 to GND. |
| ESP32 GPIO17 (UART2 send) | UNO pin 10 (receives from the ESP32) | Direct wire. 3.3 volt is read as high by the UNO. |
| UNO GND | ESP32 GND | Required. Without a shared ground nothing works. |

Do not connect the 5V pin of the UNO to the ESP32. Each board gets its power from its own USB cable.

## Optional LEDs to see the control output

Each LED goes in series with a 220 ohm resistor to GND.

| UNO pin | Shows |
|-|-|
| 5 | Hotend heater duty. Brighter means more power. |
| 6 | Bed heater duty |
| 3 | Fan speed |

## Several UNOs

The ESP32 has two free hardware serial ports (UART1 and UART2) and any pins can be assigned to them. So up to two UNOs can be connected with hardware serial, each with the same wiring as above on its own pair of ESP32 pins. A third needs another approach. The number of UNOs and their jobs are still to be decided.

## Secrets

The Wi-Fi name and password, and the device key, live in a file called `secrets.h` next to the ESP32 code. That file is ignored by git. Only `secrets.h.example` with empty values is committed.

---

---

## Verified Hardware Calibration (UNO <-> ESP32)

* **Unified Serial Rate:** All links (`USB <-> UNO`, `UNO <-> ESP32`, `plant_link_bridge.py`) run at **`9600` real baud** (`19200` in UNO `Serial`/`SoftwareSerial` code due to the 8 MHz internal clock).
* **UNO Runtime UART Pins:** `D10` (`PIN_ESP_RX`, configured with `INPUT_PULLUP`, wired directly to `ESP32 TX2 / GPIO 17`) and `D9` (`PIN_ESP_TX`, routed through a `5V -> 3.3V` resistor voltage divider into `ESP32 RX2 / GPIO 16`).
* **ICSP Reserved Pins:** `D11`, `D12`, `D13`, and `RESET` are reserved exclusively for ESP32 `ArduinoISP` flashing.
