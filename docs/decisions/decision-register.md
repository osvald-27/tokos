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
