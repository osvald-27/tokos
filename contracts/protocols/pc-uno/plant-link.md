# Laptop to UNO plant link (hardware in the loop)

Status: ASSUMED, version 0.

## What this link is for

There is no physical printer on the desk. Gazebo and ROS 2 on the laptop act as the printer's sensors and heaters. The real UNO runs the real control code. The laptop sends the UNO what the sensors would read. The UNO answers with how hard it wants to drive the heaters and the fan. The laptop feeds that back into the simulated printer. This closes the loop:

    simulated printer -> sensor frame -> UNO control code -> output frame -> simulated printer

## Wire

| Item | Value |
|-|-|
| Cable | The USB cable to the UNO |
| UNO port | The hardware serial port, the same one used to upload sketches |
| Settings | 115200 baud, 8 data bits, no parity, 1 stop bit |

## Frames

Plain text. One frame per line, ending with a newline. After the last field comes a star and a checksum.
The checksum is the XOR of every character before the star, written in decimal. It is the same rule as in contracts/protocols/esp32-uno/uno-line-protocol.md.

Sensor frame, laptop to UNO, 20 times per second:

    S <seq> <hotend_c> <bed_c> <fan_rpm> <ambient_c>*<checksum>

Example: `S 41 205.40 60.10 3180 25.00*97`

Output frame, UNO to laptop, one for every valid sensor frame:

    A <seq> <hotend_duty> <bed_duty> <fan_pwm> <state>*<checksum>

Example: `A 41 0.350 0.800 0.600 R*16`

| Field | Meaning |
|-|-|
| seq | A counter chosen by the laptop. The UNO copies it back so the laptop can measure the delay. |
| hotend_c, bed_c, ambient_c | Degrees Celsius with two decimals. The word `nan` means the sensor is broken. |
| fan_rpm | Fan speed in turns per minute |
| hotend_duty, bed_duty, fan_pwm | From 0.000 (off) to 1.000 (full power) |
| state | `R` running, `H` halted |

A line that starts with `#` is a debug message from the UNO. The laptop ignores it.

## Rules

1. The UNO answers each valid sensor frame within 20 milliseconds. It never sends an output frame on its own.
2. A frame with a bad checksum or a bad shape is ignored. The UNO may print `# bad frame`.
3. A `nan` reading means a broken sensor. The UNO halts the heaters, state `H`.
4. If no valid sensor frame arrives for 2 seconds, the UNO halts the heaters, state `H`. This is the same as a cut sensor wire in real life.
5. A halt is cleared only by the `M999` command from the ESP32, and only if sensor frames are arriving again.
6. If the laptop gets no output frame for 1 second, it sets the simulated heaters to zero. A dead controller must cool down, never heat.
7. The UNO code uses fixed buffers of 64 bytes and no `String` objects. Longer lines are dropped.
8. While the laptop bridge is running, the Arduino Serial Monitor cannot be used on the same port. Stop the bridge first.
9. The ESP32 never sees these frames. It learns the same facts through the esp32-uno protocol (M105 gives the temperatures, a halted UNO makes the ESP32 raise a fault).

## Later, with a real printer

The sensor frame is replaced by thermistor readings on the UNO analog pins. The output frame is replaced by analogWrite on the heater and fan pins. The control code in the middle does not change. The UNO code must therefore read its inputs through one small function, so only that function changes.
