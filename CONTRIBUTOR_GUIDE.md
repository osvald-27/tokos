# Tokos Contributor Guide & Architecture Blueprint

Welcome to **Tokos**. This repository is a **contract-first, multi-layer IoT and cyber-physical monorepo** that brings together embedded firmware, edge AI vision, cloud services, a web dashboard, and ROS 2 digital-twin simulations in one place.

This guide explains **why** the repository is laid out this way, **where** new code belongs, and **how** to build and flash firmware without cluttering Git.

---

## 1. How We Build Things (Core Rules)

### Contract-First Development (`contracts/`)
In a system spanning C/C++ microcontrollers (ESP32, Arduino Uno), Python/C++ ROS 2 nodes, and TypeScript/Node.js apps, integration bugs almost always happen at the boundaries.
* **Define shapes first:** Put OpenAPI specs, JSON schemas, enums, and wire protocols in `contracts/` before writing implementation code so hardware and software contributors can work in parallel.
* **No magic strings or hardcoded structs:** Never duplicate payload definitions or status codes across `apps/`, `firmware/`, or `simulation/`. Generate or validate them from `contracts/`.

### Hardware-to-Cloud Separation of Concerns
* **Deterministic real-time control (`firmware/uno-controller/`)** stays strictly isolated from **network/supervisor logic (`firmware/esp32-main/`)** and **computer vision (`firmware/esp32-vision/`)**. If Wi-Fi drops or image evaluation slows down, motion and thermal safety on the Uno keep running uninterrupted.
* **Clean Architecture (`apps/cloud-server/`)** separates core business rules (`domain/`) from database/MQTT drivers (`infrastructure/`) and HTTP/WebSocket handlers (`interfaces/`), keeping business logic testable without spinning up brokers or databases.

### Digital Twin & Hardware-in-the-Loop (`simulation/`)
* Because `simulation/` mirrors our physical hardware nodes (`controller_emulator`, `sensor_emulator`, `vision_emulator`), contributors can test cloud commands, UI streams, and `fault_injector` edge cases in Gazebo/ROS 2 before touching physical boards.

---

## 2. Firmware Build & Toolchain Workflow (`Makefile` & `bin/`)

To keep our source directories clean and avoid committing hundreds of megabytes of CMake/Ninja build artifacts, all firmware builds run through the root `Makefile` and output out-of-source into `./bin/`.

### Getting Started

1. **One-time ESP-IDF setup (skip if you already have ESP-IDF `v6.1` installed):**
   ```bash
   make setup-idf
   ```
   This runs `tools/development/setup-idf.sh` to install system dependencies, clone ESP-IDF `v6.1`, and set up the `esp32` and `esp32s3` toolchains.

2. **Compile firmware (no manual `export.sh` activation needed):**
   The `Makefile` automatically loads your ESP-IDF environment in the background whenever you run a target:
   ```bash
   make main-build     # Compiles firmware/esp32-main -> ./bin/esp32-main
   make vision-build   # Compiles firmware/esp32-vision -> ./bin/esp32-vision
   make                # Builds all firmware targets
   ```

3. **Flash, monitor, and configure:**
   ```bash
   make main-flash PORT=/dev/ttyUSB0     # Flash and open serial monitor (PORT is optional)
   make main-monitor PORT=/dev/ttyUSB0   # Open serial monitor only
   make main-menuconfig                  # Edit Kconfig and save overrides to sdkconfig.defaults
   make clean                            # Delete ./bin/ for a clean rebuild
   ```
   Run `make help` anytime to see every available command.

### Keeping Git Clean
* **Never commit `./bin/` or `build/`:** All compiled `.bin`, `.elf`, and Ninja files live in `./bin/`, which is ignored by `.gitignore`.
* **Commit `sdkconfig.defaults`, not `sdkconfig`:** Whenever you change settings in `make main-menuconfig` or `make vision-menuconfig`, `idf.py save-defconfig` writes only your customized overrides to `sdkconfig.defaults`. Commit `sdkconfig.defaults` and leave the full generated `sdkconfig` untracked.

---

## 3. Directory Map (Where Your Code Goes)

### Root Files
* `Makefile`: Standard entry point for building, flashing, and configuring firmware into `./bin/`.
* `CONTRIBUTOR_GUIDE.md`: This architecture and workflow reference.
* `.gitignore`: Configured to exclude build outputs and local secrets across all stacks (`bin/`, `build/`, `sdkconfig`, `node_modules/`, `install/`, `log/`, `.env`).

---

### `docs/` — Engineering & Architecture Knowledge Base
* **`docs/architecture/`**: High-level system design (`system-overview.md`, `five-layer-architecture.md`, `deployment-architecture.md`).
* **`docs/interfaces/`**: Human-readable boundary guides (`api-contracts.md`, `device-protocols.md`, `hardware-interfaces.md` for pinouts, UART/SPI/I2C wiring, and power budgets).
* **`docs/decisions/`**: Architecture Decision Records (`decision-register.md`). Log *Context, Decision, and Consequences* whenever you make a major library, protocol, or hardware trade-off.

---

### `contracts/` — The Single Source of Truth
* **`contracts/api/`**: REST API specifications (`openapi.yaml`) shared between `cloud-server` and `web-client`.
* **`contracts/schemas/`**: JSON Schema definitions for telemetry, printer status, print jobs, commands, and acknowledgements.
* **`contracts/enums/`**: Shared constants (`printer-status`, `thermal-level`, `fan-level`, `shape-formation`) used to generate matching C headers and TypeScript enums.
* **`contracts/protocols/`**: Wire-level framing, topic hierarchies, and checksum rules split by link (`cloud-edge/`, `esp32-uno/`, `esp32-vision/`).

---

### `apps/` — Cloud Backend & User Frontend

#### `apps/cloud-server/` (Clean Architecture Backend)
* `src/domain/`: Pure business entities, value objects, and domain rules (`auth/`, `printer/`, `print-job/`, `health/`, `telemetry/`). **Keep this free of external framework imports.**
* `src/application/`: Use cases and orchestration logic (e.g., starting a print job, processing telemetry, triggering thermal alerts).
* `src/infrastructure/`: Concrete adapters (`device-gateway/`, `messaging/`, `persistence/`, `security/`, `storage/`).
* `src/interfaces/`: Inbound entry points (`http/`, `streams/`, `workers/`).
* `tests/`: Unit and integration tests.

#### `apps/web-client/` (Frontend Dashboard)
* `src/app/`: App entry point, routing, global providers, and layout shells.
* `src/features/`: Vertical feature slices (`auth/`, `health/`, `printer/`, `print-job/`). Keep feature-specific hooks, state, and sub-components inside their own domain folder.
* `src/components/`: Reusable, domain-agnostic UI primitives (buttons, modals, charts, status badges).
* `src/services/`: Typed HTTP API clients built against `contracts/api/`.
* `src/streams/`: WebSocket / Server-Sent Events (SSE) listeners for live telemetry and camera alerts.
* `tests/`: Component and end-to-end UI tests.

---

### `firmware/` — Embedded Hardware Targets
* **`firmware/esp32-main/`**: Edge gateway and supervisor (`components/fan_monitor`, `fault_manager`, `network_manager`, `printer_interface`, `supervisor`, `telemetry`, `thermal_sensors`).
* **`firmware/esp32-vision/`**: Edge camera capture and print-defect/shape evaluation (`components/camera_driver`, `image_capture`, `shape_evaluator`).
* **`firmware/uno-controller/`**: Deterministic motion and thermal loop (`src/communication`, `controller`, `motion`, `thermal`, and `tests/`).

---

### `simulation/` — Gazebo & ROS 2 Digital Twin
* **`simulation/gazebo/`**: Bridge configs (`config/ros_gz_bridge.yaml`), launch files (`launch/`), printer URDF/SDF models (`models/tokos_printer/`), and lab environments (`worlds/tokos_lab.sdf`).
* **`simulation/ros2_ws/src/`**: ROS 2 packages mirroring physical subsystems (`controller_emulator`, `fault_injector`, `printer_description`, `printer_plant`, `sensor_emulator`, `vision_emulator`).
* **`simulation/scenarios/` & `simulation/tests/`**: Automated fault scenarios and hardware-in-the-loop verification suites.

---

### `infra/` & `tools/` — Deployment & Developer Tooling
* **`infra/`**: CI pipelines (`ci/`), container definitions (`docker/`), observability configs (`monitoring/`), and frontend deployment settings (`vercel/`).
* **`tools/`**:
  * `tools/code-generation/`: Scripts that generate C headers and TypeScript types from `contracts/`.
  * `tools/development/`: Local environment setup scripts (including `setup-idf.sh`).
  * `tools/protocol-testing/`: CLI scripts and mock packet generators for testing serial and MQTT links.

---

---

---

## 4. Hardware & Embedded Cautions (Read Before Wiring or Flashing)

* **Always Connect `GND` First and Disconnect `GND` Last:** Never connect signal lines (`TX/RX`, `SPI`, `RESET`) between the 5V Arduino UNO and 3.3V ESP32 without a shared `GND` rail already connected. Without a common ground reference, 5V pull-up current leaks through the ESP32's internal ESD protection diodes (parasitic back-powering), which can permanently damage GPIOs.
* **Protect 3.3V ESP32 Inputs from 5V UNO Outputs:** ESP32 GPIOs are **not 5V-tolerant**. Any signal driven by the UNO into the ESP32—specifically **UNO `D12` (`MISO`) -> ESP32 `D19`** during ICSP flashing and **UNO `D9` (`TX`) -> ESP32 `GPIO 16` (`RX2`)** during runtime UART—must pass through a resistor voltage divider (`5V` -> `~3.3V`).
* **Never Assign Runtime Peripherals to UNO `D11`, `D12`, `D13`, or `RESET`:** Those pins form the ICSP programming bus. Keep `D10` (`PIN_ESP_RX` with `INPUT_PULLUP`) and `D9` (`PIN_ESP_TX`) for the ESP32 UART link so the board can be flashed anytime without hardware conflicts.

* **Unified `9600` Baud Rate & 8 MHz UNO Clock:** Because the physical UNO runs at 8 MHz (half of 16 MHz), `19200` in UNO `Serial`/`SoftwareSerial` code outputs **`9600` real baud** on the wire, and `ioMillis()` scales `millis() * 2UL`. Keep `plant_link_bridge.py` (`B9600`, `200 ms` frame period), Serial Monitors, and ESP32 `UART_NUM_2` locked to **`9600` baud**.
* **Respect AVR 2 KB SRAM Limits (No Heap / No Large Stack Buffers):** Never use `String` or large local arrays inside `firmware/uno-controller/src/`. Keep constant diagnostic strings in Flash (`PROGMEM` / `F()`) and validate every logic change with `bash firmware/uno-controller/tests/native/run_tests.sh` (`76 checks passed`) before flashing.
* **Disconnect Programmer Jumpers Before Runtime UART Testing:** ESP32 `RX2` (`GPIO 16`) is shared between `ArduinoISP` `RESET` and `UART_NUM_2` RX. Unplug the 5 programmer jumpers from the UNO (`GND` last) before wiring and testing live UART communication.
