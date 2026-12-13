# Decision register

Each entry has Context, Decision and Consequences.

## ADR-001: ROS 2 Jazzy and Gazebo Harmonic, run in Docker on Kali

Context: Kali is Debian based and ROS 2 binaries are built for Ubuntu. ROS 2 Jazzy is paired with Gazebo Harmonic, and both are long term support releases.
Decision: Run ROS 2 Jazzy, Gazebo Harmonic and `ros_gz` in a container built from `infra/docker/sim.Dockerfile`. The repository is mounted into the container.
Consequences: No ROS install on the host. The GUI needs display and GPU pass through (software rendering is the fallback). If your versions differ, change the base image and the `ros-<distro>-ros-gz` package name. Check what you have with `dpkg -l` and a filter on `gz-sim`.

## ADR-002: SDF is the single source of truth for the Gazebo model

Context: The guide puts URDF and Xacro in `printer_description`. Gazebo reads SDF natively. Keeping both in step by hand will drift.
Decision: `simulation/gazebo/models/tokos_printer/model.sdf` is the source. The joint names `x_joint`, `y_joint`, `z_joint` and the topic names are an interface, checked by `simulation/tests/test_gazebo_assets.py`. A URDF for RViz is generated later, not written by hand.
Consequences: One place to edit geometry. The placeholder 220 by 220 by 250 millimetre volume must be replaced from the FreeCAD model.

## ADR-003: The controller emulator implements an assumed UNO line protocol

Context: The UNO firmware is not reviewed yet (D01).
Decision: `contracts/protocols/esp32-uno/uno-line-protocol.md` states the assumed protocol (numbered and checksummed lines, ok, Resend, M105, M114, M115, withheld ok on long waits, limited planner and receive queue). The emulator and the future ESP32 `printer_interface` both follow that file.
Consequences: When the real firmware is read, the contract changes first, then the emulator. The PID gains and safety numbers in the emulator are simulation defaults and must not be copied to the real printer.

## ADR-004: Launch files live in `printer_description` for now

Context: The tree has no bringup package.
Decision: `printer_description/launch/sim.launch.py` starts the whole simulation.
Consequences: Slightly odd place. Proposal: add `printer_bringup` when a second launch file appears.

## ADR-005: Faults are injected as JSON on one topic, governed by the contract

Context: Rule 1 of the contributor guide says payloads are defined in `contracts/` first.
Decision: `contracts/enums/fault-kind.yaml` lists fault kinds and which node owns each. `contracts/schemas/sim-fault.schema.json` defines the message. A test keeps the enum and the code in step.
Consequences: Adding a fault means: edit the enum, edit the schema, add it to the owning node, add a scenario.

## ADR-006: All simulation nodes run on simulation time

Context: Gazebo can run faster or slower than real time. Heater models and the UNO emulator must stay consistent with the motion they cause.
Decision: Every node uses `use_sim_time`. The emulator receives time as an argument and never reads a clock.
Consequences: The ESP32 host build must also take time from an injectable source. Tools that wait in wall clock time (`uno_host.py`) need longer timeouts when the real time factor is below 1.

## ADR-007: Plain HTTP between the ESP32 and the server for now

Context: The server moves from the laptop to Vercel and then to Huawei Cloud. Vercel cannot hold an MQTT connection. I first proposed MQTT with HTTPS for files (decision D22) and changed my mind.
Decision: The ESP32 starts every conversation with plain HTTP requests, described in contracts/protocols/cloud-edge/lan-http.md. The progress stream on the browser becomes a short repeated status request when the server runs on Vercel.
Consequences: The same ESP32 code works on all three servers, only the address changes. HTTP on the laptop has no encryption, so it is allowed only on the phone hotspot. The address must be https before the server leaves the laptop.

## ADR-008: The UNO talks to the ESP32 with software serial

Context: The UNO has one hardware serial port and the USB cable uses it, for the plant link and for uploads.
Decision: The ESP32 link uses pins 10 and 11 with SoftwareSerial at 19200 baud. The plant link keeps the hardware port.
Consequences: Slower link, enough for short status lines. Uploading never needs the ESP32 unplugged. If the real printer needs more speed, an Arduino with a second hardware port is the fix.

## ADR-009: The simulation is a hardware in the loop test

Context: There is no printer on the desk, and the UNO and ESP32 are real.
Decision: Gazebo and ROS 2 act as the printer and send sensor values to the real UNO over USB (contracts/protocols/pc-uno/plant-link.md). The UNO sends heater and fan output back. A person changes values with the override message (contracts/schemas/sim-override.schema.json).
Consequences: The UNO control code is tested on real hardware. The software UNO in simulation/ros2_ws stays as a fast test without hardware.

## ADR-006 update: real time for the hardware in the loop test

Context: ADR-006 says every node runs on simulation time. That is right for the software UNO. A real UNO runs on the wall clock and cannot be sped up or slowed down.
Decision: In the hardware in the loop test the plant, the sensors and the serial bridge run on wall clock time and send sensor frames at 20 times per second. Gazebo follows and only draws the result. The software UNO tests keep simulation time.
Consequences: The Gazebo real time factor must stay close to 1 when the real UNO is connected. The plant and sensor nodes need a setting to choose wall clock time or simulation time. That setting is added when the serial bridge is written.
