// firmware/uno-controller/src/main.ino
#include <SoftwareSerial.h>

// RX = Pin 10, TX = Pin 9 (Connect Pin 9 -> Voltage Divider -> ESP32 GPIO 16)
SoftwareSerial espSerial(10, 9);

float hotendTemp = 25.0;
float bedTemp = 25.0;
int fanRpm = 0;

void setup() {
  Serial.begin(19200);   // 9600 real baud on 8 MHz UNO    // USB-UART link to ROS 2 / Gazebo
  espSerial.begin(19200); // 9600 real baud on 8 MHz UNO   // SoftwareSerial link to ESP32 (9600 baud is most reliable for SoftwareSerial)
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println("UNO_READY");
}

void loop() {
  // 1. Read simulated sensor data from ROS 2 over USB
  // Expected format: "SENS:T210.5,B60.0,F3000\n"
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("SENS:")) {
      parseSensorFrame(line.substring(5));
      
      // Local autonomous safety check (independent of Wi-Fi/ESP32)
      bool fault = (hotendTemp > 260.0 || bedTemp > 110.0);
      digitalWrite(LED_BUILTIN, fault ? HIGH : LOW);

      // 2. Forward processed state to physical ESP32 pins
      String espPayload = "TOKOS|T:" + String(hotendTemp, 1) + 
                          "|B:" + String(bedTemp, 1) + 
                          "|F:" + String(fanRpm) + 
                          "|FAULT:" + String(fault ? 1 : 0);
      espSerial.println(espPayload);

      // Acknowledge back to ROS 2 over USB
      Serial.println("OK:" + espPayload);
    }
  }
}

void parseSensorFrame(String data) {
  int tIdx = data.indexOf('T');
  int bIdx = data.indexOf(",B");
  int fIdx = data.indexOf(",F");
  if (tIdx != -1 && bIdx != -1 && fIdx != -1) {
    hotendTemp = data.substring(tIdx + 1, bIdx).toFloat();
    bedTemp = data.substring(bIdx + 2, fIdx).toFloat();
    fanRpm = data.substring(fIdx + 2).toInt();
  }
}
