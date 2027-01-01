// Tokos UNO controller, version 0.2
//
// Separation between Sprint 2.5 Physical-Twin Experiment and Real Printer Hardware:
//   TOKOS_USE_USB_PLANT == 1 : Experimental HIL mode (sensors arrive over USB S-frames,
//                              outputs + X/Y/Z motion frames stream back over USB to Gazebo).
//   TOKOS_USE_USB_PLANT == 0 : Production mode (reads 100k NTC thermistors on A0/A1,
//                              drives PWM on D5/D6/D3, and talks to ESP32 on D10/D9).
//
// In BOTH modes, the UNO <-> ESP32-Main production link on D10 (RX) and D9 (TX) at 9600 real
// baud (19200 in code on 8 MHz internal clock) is 100% identical.
#include <math.h>
#include <SoftwareSerial.h>

#include "src/communication/text.h"
#include "src/controller/firmware.h"

#define TOKOS_USE_USB_PLANT 1

// Production UART link to ESP32-Main (D11/D12/D13/RESET stay free for ICSP programming)
static const uint8_t PIN_ESP_RX = 10;
static const uint8_t PIN_ESP_TX = 9;

// Production Actuator PWM Pins (LEDs + 220 ohm resistors in breadboard test, MOSFETs in prod)
static const uint8_t PIN_HOTEND = 5;
static const uint8_t PIN_BED    = 6;
static const uint8_t PIN_FAN    = 3;

#if !TOKOS_USE_USB_PLANT
// Production Analog Thermistor Pins (100k NTC with 4.7k pullup to 5V)
static const uint8_t PIN_THERM_HOTEND = A0;
static const uint8_t PIN_THERM_BED    = A1;
static uint32_t s_last_adc_ms = 0;

static float read_ntc_celsius(uint8_t analog_pin) {
  int raw = analogRead(analog_pin);
  if (raw <= 8 || raw >= 1015) return NAN;  // Open or shorted thermistor
  float r_ntc = 4700.0f * ((float)raw / (1023.0f - (float)raw));
  // Beta = 3950 K, R25 = 100,000 ohm
  float inv_t = (1.0f / 298.15f) + (logf(r_ntc / 100000.0f) / 3950.0f);
  return (1.0f / inv_t) - 273.15f;
}
#endif

SoftwareSerial espSerial(PIN_ESP_RX, PIN_ESP_TX);

// Physical UNO runs at 8 MHz internal clock (half of 16 MHz), so multiply millis() by 2 for real time.
static uint32_t ioMillis(void*) { return millis() * 2UL; }
static void ioConsole(void*, const char* text) { Serial.print(text); }
static void ioEsp(void*, const char* text) { espSerial.print(text); }

static void ioOutputs(void*, float hotend, float bed, float fan) {
  analogWrite(PIN_HOTEND, (int)(hotend * 255.0f + 0.5f));
  analogWrite(PIN_BED, (int)(bed * 255.0f + 0.5f));
  analogWrite(PIN_FAN, (int)(fan * 255.0f + 0.5f));
}

#if TOKOS_USE_USB_PLANT
static uint32_t s_last_pos_tx_ms = 0;

// Emit checksummed Gazebo position frame: "P <x_mm> <y_mm> <z_mm>*<checksum>\n"
static void ioPosition(void*, float x_mm, float y_mm, float z_mm) {
  uint32_t now = ioMillis(nullptr);
  if ((uint32_t)(now - s_last_pos_tx_ms) < 80UL) return;  // cap at ~12.5 Hz over 9600 baud
  s_last_pos_tx_ms = now;

  char buf[48];
  size_t n = tokos::append_str(buf, sizeof(buf), 0, "P ");
  n = tokos::append_fixed(buf, sizeof(buf), n, x_mm, 2);
  n = tokos::append_str(buf, sizeof(buf), n, " ");
  n = tokos::append_fixed(buf, sizeof(buf), n, y_mm, 2);
  n = tokos::append_str(buf, sizeof(buf), n, " ");
  n = tokos::append_fixed(buf, sizeof(buf), n, z_mm, 2);
  uint8_t cs = tokos::xor_checksum(buf, n);
  n = tokos::append_str(buf, sizeof(buf), n, "*");
  n = tokos::append_int(buf, sizeof(buf), n, (long)cs);
  tokos::append_str(buf, sizeof(buf), n, "\n");
  Serial.print(buf);
}
#endif

static tokos::FirmwareIo io = {
  nullptr,
  ioMillis,
  ioConsole,
  ioEsp,
  ioOutputs,
#if TOKOS_USE_USB_PLANT
  ioPosition
#else
  nullptr
#endif
};

static tokos::Firmware firmware(io);

void setup() {
  pinMode(PIN_HOTEND, OUTPUT);
  pinMode(PIN_BED, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  analogWrite(PIN_HOTEND, 0);
  analogWrite(PIN_BED, 0);
  analogWrite(PIN_FAN, 0);

  Serial.begin(19200);     // 9600 real baud on 8 MHz UNO (USB plant-link / debug)
  espSerial.begin(19200);  // 9600 real baud on 8 MHz UNO (production link to ESP32-Main)
  pinMode(PIN_ESP_RX, INPUT_PULLUP);

#if TOKOS_USE_USB_PLANT
  Serial.println(F("# Tokos UNO 0.2 ready [HIL_USB_PLANT]"));
#else
  Serial.println(F("# Tokos UNO 0.2 ready [PRODUCTION_ADC]"));
#endif
}

void loop() {
  if (Serial.available() > 0) {
    while (Serial.available() > 0) firmware.on_console_byte((char)Serial.read());
  } else {
    while (espSerial.available() > 0) firmware.on_esp_byte((char)espSerial.read());
  }

#if !TOKOS_USE_USB_PLANT
  uint32_t now = ioMillis(nullptr);
  if ((uint32_t)(now - s_last_adc_ms) >= 100UL) {
    s_last_adc_ms = now;
    firmware.feed_sensors(read_ntc_celsius(PIN_THERM_HOTEND), read_ntc_celsius(PIN_THERM_BED), 0.0f, 25.0f);
  }
#endif
http://10.45.243.193:8090/
  firmware.poll();
}
