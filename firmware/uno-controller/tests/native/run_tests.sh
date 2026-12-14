#!/bin/bash
# Builds the firmware logic for a normal computer and runs the tests. No board needed.
cd "$(dirname "$0")" || exit 1
mkdir -p build
g++ -std=c++11 -Wall -Wextra -O1 \
  ../../src/communication/text.cpp ../../src/communication/frames.cpp \
  ../../src/thermal/pid.cpp ../../src/thermal/thermal_controller.cpp \
  ../../src/motion/virtual_motion.cpp ../../src/controller/firmware.cpp \
  test_firmware.cpp -o build/test_firmware -lm || exit 1
chmod +x build/test_firmware
./build/test_firmware
