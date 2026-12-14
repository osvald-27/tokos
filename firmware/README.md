# Tokos Firmware Architecture & Hardware Integration Guide

This guide documents the verified hardware interfaces, clock/baud calibration, AVR memory architecture, voltage-level protection, and ICSP recovery workflow for the Tokos embedded controllers (`uno-controller`, `esp32-main`, and `esp32-vision`).

---

## 1. System Topology & Separation of Concerns

Tokos separates deterministic real-time printer control from edge networking and computer vision:

1. **Arduino UNO (`firmware/uno-controller/`):**
   * Executes closed-loop PID heater control, closed-loop fan speed trimming, virtual motion kinematics, and autonomous safety halts (`HALT_THERMISTOR`, `HALT_MAXTEMP`, `HALT_HEATING`, `HALT_SENSOR_TIMEOUT`, `HALT_ESTOP`).
   * **Zero dynamic heap allocation (`malloc`/`String` forbidden):** All protocol parsing, checksums, and telemetry formatting run in fixed static buffers so the 2,048-byte ATmega328P SRAM remains deterministic over multi-hour prints.
   * **Independent local safety:** Thermal runaway protection and `M112` emergency stop operate locally on the UNO regardless of Wi-Fi or cloud availability.
2. **ESP32 Main Gateway (`firmware/esp32-main/`):**
   * Runs FreeRTOS tasks for UART command streaming/flow control (`UART_NUM_2`), telemetry aggregation, fault supervision, and edge-to-cloud HTTP/MQTT transport.
3. **ESP32-CAM Vision Node (`firmware/esp32-vision/`):**
   * Captures print-bed frames and evaluates geometric/surface anomalies at the edge, reporting status to `esp32-main`.

---

## 2. Clock Calibration & Unified `9600` Baud Rate

* **Physical UNO 8 MHz Internal Clock:** Our physical ATmega328P runs off its internal **8 MHz** RC oscillator rather than an external 16 MHz crystal (exact 0.5x clock speed). Because the Arduino AVR core compiles with `F_CPU = 16000000L`, all hardware timers and UART baud dividers run at half speed on the physical pins:
  * `Serial.begin(19200)` and `espSerial.begin(19200)` in `uno-controller.ino` produce an exact, low-drift **`9600` real baud** on both USB (`/dev/ttyACM0`) and `SoftwareSerial` (`D10` / `D9`).
  * `ioMillis()` returns `millis() * 2UL` so PID derivative/integral terms (`dt`) and the 2,000 ms `sensor_timeout_ms` watchdog match real-world wall time.
* **Why `9600` Baud Is Unified Across All Links:** At 8 MHz internal RC clock tolerance (~1–2%), high baud rates (`57600` / `115200`) suffer framing errors and dropped bytes. Standardizing every serial endpoint—UNO USB (`Serial`), UNO-to-ESP32 (`espSerial`), ESP32 `UART_NUM_2`, Arduino Serial Monitor, and `plant_link_bridge.py` (`FRAME_PERIOD_S = 0.2`)—at **`9600` real baud** eliminates framing drops and buffer overruns.
* *(Note: If replacing the ATmega328P-PU with a chip fused for an external 16 MHz crystal, change `19200` to `9600` and `millis() * 2UL` to `millis()` in `uno-controller.ino`.)*

---

## 3. Verified Pinout & Voltage-Level Protection

UNO **Pins `D11`, `D12`, `D13`, and `RESET`** are strictly reserved for the ICSP programming bus so runtime peripherals never collide with ISP flashing.

| Arduino UNO Pin | Signal / Macro | Connected To | Voltage & Electrical Rule |
| :--- | :--- | :--- | :--- |
| **D10** | `PIN_ESP_RX` (UNO RX) | ESP32 `UART2 TX` (`GPIO 17`) | Direct (`3.3V` logic HIGH exceeds ATmega328P `3.0V` threshold); `INPUT_PULLUP` enabled to prevent floating noise when ESP32 is unplugged |
| **D9** | `PIN_ESP_TX` (UNO TX) | ESP32 `UART2 RX` (`GPIO 16` / `RX2`) | **5V -> 3.3V resistor voltage divider required** (e.g., `1kΩ` + `2kΩ`, or `10kΩ` series + `20kΩ` to GND) |
| **D5** | `PIN_HOTEND` | Hotend heater indicator (LED + `220Ω`) | 5V hardware PWM (`analogWrite`) |
| **D6** | `PIN_BED` | Heated bed indicator (LED + `220Ω`) | 5V hardware PWM (`analogWrite`) |
| **D3** | `PIN_FAN` | Part-cooling fan indicator (LED + `220Ω`) | 5V hardware PWM (`analogWrite`) |
| **D11 / D12 / D13 / RESET** | ICSP Bus (`MOSI`/`MISO`/`SCK`/`RST`) | ESP32 ISP Programmer | Reserved for ICSP flashing only |

---

## 4. AVR Stack & Protocol Resilience (`firmware.cpp`)

To run comfortably inside the ATmega328P's **2,048 bytes of SRAM** alongside `HardwareSerial` and `SoftwareSerial`:
* **Bounded Stack Frames:** `execute()` scopes `ParsedLine` so its buffer is freed before entering `dispatch()`, `dispatch()` uses a compact 7-slot parameter table (`X, Y, Z, E, F, S, N`), and `M105` formats temperature/duty telemetry in a single 68-byte buffer.
* **Non-Blocking Console Queries:** On the USB console channel (`kConsole`), read-only status queries (`M105`, `M114`, `M115`) and `M410` execute immediately without waiting behind deferred commands (`M109`, `M190`, `G28`, `M400`), while `kEsp` preserves strict `kQueueDepth = 2` flow control.
* **Inbound Prefix Filtering & Echo Immunity:** `Firmware::on_line()` ignores any line not starting with `S`, `G`, `M`, or `N` (case-insensitive), preventing echoed TX fragments on damaged/looped `D0 (RX)` lines from triggering `echo:Unknown command:` loops.

---

## 5. Flashing the UNO via ESP32 (`ArduinoISP` ICSP Workflow)

When the UNO's USB-serial `D0 (RX)` pin is unresponsive (`avrdude: not in sync: resp=0x00`), flash over ICSP using a 30-pin **ESP32-WROOM DevKit** running `File > Examples > 11.ArduinoISP > ArduinoISP`.

### ESP32 `ArduinoISP` Pin Configuration
```cpp
#define RESET     16  // Wired to RX2 on 30-pin ESP32 DevKit
#define LED_HB    2   // Onboard blue heartbeat LED
#define LED_ERR   4
#define LED_PMODE 5

#define USE_OLD_STYLE_WIRING
#define ARDUINOISP_PIN_MOSI 23
#define ARDUINOISP_PIN_MISO 19
#define ARDUINOISP_PIN_SCK  18
```

### Single-Side Wiring (5 Connections)
1. **Common Ground (Connect FIRST, Disconnect LAST):** ESP32 `GND` -> Breadboard `-` rail <- UNO `GND`.
2. **Reset:** ESP32 `RX2` (`GPIO 16`) -> UNO `RESET`.
3. **Clock (`SCK`):** ESP32 `D18` -> UNO `D13`.
4. **Data Out (`MOSI`):** ESP32 `D23` -> UNO `D11`.
5. **Data In (`MISO` with 5V -> 3.3V Divider):** UNO `D12` -> `10kΩ` -> **Tap to ESP32 `D19`** -> `10kΩ` -> `10kΩ` -> Breadboard `-` rail (`GND`).

### Flashing & Verification Steps
1. Close all Serial Monitors so `/dev/ttyUSB0` is free.
2. In Arduino IDE: **Tools > Board: `Arduino Uno`**, **Tools > Port: `/dev/ttyUSB0`**, **Tools > Programmer: `Arduino as ISP`**.
3. Click **Sketch > Upload Using Programmer** (`Ctrl + Shift + U`).
4. **Disconnect the 5 programmer wires (`GND` last)** before running runtime UART (`GPIO 16` is shared with `UART2 RX`).
5. Run the hardware-in-the-loop simulator:
   ```bash
   python3 tools/protocol-testing/plant_link_bridge.py /dev/ttyACM0
   ```
