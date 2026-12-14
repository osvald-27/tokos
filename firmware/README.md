# Tokos Firmware Guide (`uno-controller`, `esp32-main`, `esp32-vision`)

This document captures the verified hardware pinouts, clock/baud calibration, voltage-level rules, and ISP flashing workflow for the Tokos embedded controllers.

---

## 1. Arduino UNO Hardware Notes & Unified `9600` Baud Rate

* **8 MHz Internal Clock Calibration:** Our physical Arduino UNO runs on its internal **8 MHz** RC oscillator rather than the 16 MHz external crystal (half speed). Because the Arduino AVR core compiles assuming 16 MHz (`F_CPU = 16000000L`), **every baud rate and timer in UNO code runs at 0.5x speed on the wire**:
  * Writing `Serial.begin(19200)` and `espSerial.begin(19200)` outputs an exact, drift-free **`9600` real baud** on both USB (`/dev/ttyACM0`) and SoftwareSerial (`Pins 10 / 9`).
  * `ioMillis` multiplies `millis() * 2UL` so thermal timeouts and PID intervals track real-world wall time.
* **Unified `9600` Baud Everywhere:** All serial endpoints—UNO USB (`Serial`), UNO-to-ESP32 UART (`espSerial`), ESP32 `UART_NUM_2`, Arduino Serial Monitor, and `plant_link_bridge.py`—are standardized at **`9600` real baud** to eliminate framing errors and dropped characters.

---

## 2. Pin Allocations (Zero ISP Conflict)

UNO **Pins 11, 12, 13, and RESET** are strictly reserved for ICSP flashing so runtime peripherals never collide with the programmer.

| Arduino UNO Pin | Function | Connected To | Voltage / Protection Rule |
| :--- | :--- | :--- | :--- |
| **D10** | `PIN_ESP_RX` (UNO receives) | ESP32 `UART2 TX` (`GPIO 17`) | Direct (`3.3V` -> `5V` logic HIGH is valid) |
| **D9** | `PIN_ESP_TX` (UNO sends) | ESP32 `UART2 RX` (`GPIO 16`) | **MUST use a 5V -> 3.3V voltage divider** |
| **D5** | `PIN_HOTEND` (PWM) | Hotend heater LED + 220Ω | 5V PWM output |
| **D6** | `PIN_BED` (PWM) | Bed heater LED + 220Ω | 5V PWM output |
| **D3** | `PIN_FAN` (PWM) | Cooling fan LED + 220Ω | 5V PWM output |
| **D11 / D12 / D13 / RESET** | ICSP Programming Bus | ESP32 ISP Programmer | Reserved for flashing only |

---

## 3. Flashing the Arduino UNO via ESP32 (`ArduinoISP`)

If the UNO's onboard USB-to-serial `RX` pin (`D0`) is unresponsive (`avrdude: not in sync: resp=0x00`), use an **ESP32-WROOM DevKit** running `File > Examples > 11.ArduinoISP > ArduinoISP` as an ICSP programmer.

### `ArduinoISP` Sketch Configuration (on ESP32)
```cpp
#define RESET     16  // Wired to RX2 on 30-pin ESP32 DevKit
#define LED_HB    2   // Onboard blue status LED
#define LED_ERR   4
#define LED_PMODE 5

#define USE_OLD_STYLE_WIRING
#define ARDUINOISP_PIN_MOSI 23
#define ARDUINOISP_PIN_MISO 19
#define ARDUINOISP_PIN_SCK  18
```

### Single-Side ESP32-to-UNO Programmer Wiring
1. **Common Ground (Connect FIRST, Disconnect LAST):** ESP32 `GND` -> Breadboard `-` rail <- UNO `GND`.
2. **Reset:** ESP32 `RX2` (`GPIO 16`) -> UNO `RESET`.
3. **Clock (`SCK`):** ESP32 `D18` -> UNO `D13`.
4. **Data Out (`MOSI`):** ESP32 `D23` -> UNO `D11`.
5. **Data In (`MISO` with 5V -> 3.3V Divider):** UNO `D12` -> `10kΩ` -> **Tap to ESP32 `D19`** -> `10kΩ` -> `10kΩ` -> Breadboard `-` rail (`GND`).

### Upload Steps in Arduino IDE
1. Close all Serial Monitors so `/dev/ttyUSB0` is not busy.
2. Select **Tools > Board: `Arduino Uno`**, **Tools > Port: `/dev/ttyUSB0`**, and **Tools > Programmer: `Arduino as ISP`**.
3. Click **Sketch > Upload Using Programmer** (`Ctrl + Shift + U`).
4. **Unplug the 5 programmer wires from the UNO** before testing runtime UART communication on `D9`/`D10` or `GPIO 16`.
