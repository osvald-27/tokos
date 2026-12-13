# Gazebo simulation, slice 1

This slice gives you a moving printer in Gazebo that is driven by an emulated UNO, with heater and fan physics behind it and a fault injector on top. It is the base for the vision emulator and the ESP32 host build.

## What runs

```text
 ESP32 host build or uno_host.py
        │  serial device /tmp/tokos/uno_tty (pseudo terminal)
        ▼
 controller_emulator  (software UNO: line protocol, planner, heater PID, safety halts)
   │ duty, pwm                │ joint targets
   ▼                          ▼
 printer_plant            ros_gz_bridge ───► Gazebo (printer_lab.sdf, tokos_printer model, camera)
   │ true temp, rpm
   ▼
 sensor_emulator  (noise, quantisation, open or short thermistor, lost tach)
   │ sensed temp, rpm
   └──────────► back to controller_emulator and, later, to the ESP32 HAL mocks

 fault_injector ──► /tokos/fault/cmd ──► printer_plant and sensor_emulator
```

## Topics

| Topic | Type | From to | Meaning |
|-|-|-|-|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo to ROS | Simulation time. Every node uses it. |
| `/tokos/x/cmd_pos`, `/tokos/y/cmd_pos`, `/tokos/z/cmd_pos` | `std_msgs/Float64` | controller to Gazebo | Joint position in metres |
| `/tokos/joint_states` | `sensor_msgs/JointState` | Gazebo to ROS | Where the joints really are |
| `/tokos/camera/image_raw` | `sensor_msgs/Image` | Gazebo to ROS | Bed camera, 640 by 480, 10 Hz |
| `/tokos/plant/hotend_duty`, `bed_duty`, `fan_pwm` | `Float64` | controller to plant | Heater power 0 to 1, fan 0 to 1 |
| `/tokos/plant/hotend_temp_c`, `bed_temp_c`, `fan_rpm` | `Float64` | plant to sensor | The truth |
| `/tokos/sensor/hotend_temp_c`, `bed_temp_c`, `fan_rpm`, `ambient_temp_c` | `Float64` | sensor to controller | What can be measured. NaN means invalid. |
| `/tokos/fault/cmd` | `std_msgs/String` (JSON) | injector to plant and sensor | Shape set by `contracts/schemas/sim-fault.schema.json` |

## How to run (inside the container, see ADR-001)

Build the image and open a shell:

```text
docker compose -f infra/docker/sim.compose.yml build
docker compose -f infra/docker/sim.compose.yml run sim
```

Inside the container:

```text
cd /tokos/simulation/ros2_ws
colcon build
source install/setup.bash
ros2 launch printer_description sim.launch.py scenario:=/tokos/simulation/scenarios/heater_failure_hotend.yaml
```

In a second shell in the same container, stream a job the way the ESP32 will:

```text
python3 /tokos/tools/protocol-testing/uno_host.py /tmp/tokos/uno_tty /tokos/simulation/scenarios/warmup_and_square.gcode
```

Run the pure Python tests (no ROS needed, they close the physical loop on their own):

```text
cd /tokos/simulation/tests
python3 -m pytest -q
```

No window? Add `headless:=true` to the launch. If rendering is slow, the compose file already sets software rendering.

## What was checked and what was not

| Item | State |
|-|-|
| Plant, sensor, UNO emulator, fault scenarios, kinematics, serial streaming through a pseudo terminal | Tested in a scratch copy first, run the tests yourself to confirm |
| SDF files are well formed, joint names and limits match the controller mapping, every topic in the SDF is in the bridge file | Tested here |
| Gazebo itself loading the world, plugin parameter names, the bridge, the launch file, the Docker build, the ROS node wrappers | NOT run. The build machine had no Gazebo, no ROS and no network. Expect small fixes on first launch. |

## Known limits of this slice

- Motion is constant speed, no acceleration. The UNO emulator is exact about what the host can observe, not about step pulses.
- Gazebo shows the machine moving. It does not show plastic being laid down yet. That is slice 2 (see below).
- All dimensions and thermal numbers are placeholders. Replace them from the FreeCAD model and from a measured step response.
- The host tool waits in wall clock time. If Gazebo runs slower than real time, raise its timeout.

## Next slices

1. Deposit visual: one thin box per layer spawned at the nozzle, so the camera sees a part grow. A malformed variant (shifted layers, loose strands) feeds the vision emulator.
2. `vision_emulator`: reads `/tokos/camera/image_raw`, compares with the expected silhouette, publishes ShapeFormation (S, M, U) over the `esp32-vision` protocol.
3. ESP32 host build: `firmware/esp32-main` compiled for Linux, opening `/tmp/tokos/uno_tty`.
4. Scenario runner that evaluates the `expect` lines in `simulation/scenarios`.

## Update: with the real UNO

Everything above uses the software UNO (`controller_emulator`). That is the fast test with no hardware.
For the hardware in the loop test the software UNO is replaced by a serial bridge to the real UNO. The bridge sends sensor frames and reads output frames as described in `contracts/protocols/pc-uno/plant-link.md`. The plant, the sensors and the fault injector stay as they are. See ADR-006 update in the decision register for the time rule.
