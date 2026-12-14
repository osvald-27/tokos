// Tokos UNO controller, version 0.1
//
// This file only connects the real pins and serial ports to the logic in src/.
// The logic itself is tested on a normal computer (see tests/native).
//
// USB cable      : plant link at 9600 real baud / 19200 in code (sensor frames in, output frames out) and a command console
// Pins 10 and 9  : software serial to the ESP32 at 9600 real baud / 19200 in code (10 receives, 9 sends)
// Pin 5, 6, 3    : PWM for the hotend heater, the bed heater and the fan (put an LED and 220 ohm on each)
#include <SoftwareSerial.h>

#include "src/controller/firmware.h"

static const uint8_t PIN_ESP_RX = 10;
static const uint8_t PIN_ESP_TX = 9;
static const uint8_t PIN_HOTEND = 5;
static const uint8_t PIN_BED = 6;
static const uint8_t PIN_FAN = 3;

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

static tokos::FirmwareIo io = {nullptr, ioMillis, ioConsole, ioEsp, ioOutputs};
static tokos::Firmware firmware(io);

void setup() {
  pinMode(PIN_HOTEND, OUTPUT);
  pinMode(PIN_BED, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  analogWrite(PIN_HOTEND, 0);
  analogWrite(PIN_BED, 0);
  analogWrite(PIN_FAN, 0);
  Serial.begin(19200);
  espSerial.begin(19200);
  pinMode(PIN_ESP_RX, INPUT_PULLUP);
  Serial.println(F("# Tokos UNO 0.1 ready"));
}

void loop() {
  if (Serial.available() > 0) {
    while (Serial.available() > 0) firmware.on_console_byte((char)Serial.read());
  } else {
    while (espSerial.available() > 0) firmware.on_esp_byte((char)espSerial.read());
  }
  firmware.poll();
}
