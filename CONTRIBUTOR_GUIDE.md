# Tokos Contributor Guide & Architecture Blueprint

Welcome to **Tokos**. This repository is organized as a **contract-first, multi-layer IoT and cyber-physical monorepo** designed to connect embedded hardware, edge AI vision, cloud services, web dashboards, and ROS 2 digital-twin simulations under a single source of truth.

This guide explains **why** the repository is structured this way and **where** your code belongs.

---

## 1. Architectural Philosophy: Why This Structure?

### Contract-First Development (`contracts/`)
In a system spanning C/C++ microcontrollers (ESP32, Arduino Uno), Python/C++ ROS 2 nodes, and TypeScript/Node.js cloud/web apps, integration bugs usually happen at the boundaries.
* **Defense:** By isolating OpenAPI specs, JSON schemas, enums, and wire protocols in `contracts/`, hardware and software teams can work in parallel without blocking each other.
* **Rule:** Never hardcode payload structures or status codes in `apps/`, `firmware/`, or `simulation/`. Define them in `contracts/` first, then generate or validate against them.

### Hardware-to-Cloud Separation of Concerns
* **Real-time determinism (`firmware/uno-controller/`)** is strictly isolated from **network/supervisor logic (`firmware/esp32-main/`)** and **computer vision (`firmware/esp32-vision/`)**. If Wi-Fi drops or vision processing lags, motion and thermal safety on the Uno remain uninterrupted.
* **Clean Architecture (`apps/cloud-server/`)** separates core business rules (`domain/`) from database/MQTT drivers (`infrastructure/`) and HTTP/WebSocket handlers (`interfaces/`), making business logic testable without spinning up brokers or databases.

### Digital Twin & Hardware-in-the-Loop (`simulation/`)
* **Defense:** Having `simulation/` mirror the exact nodes of the physical hardware (`controller_emulator`, `sensor_emulator`, `vision_emulator`) allows contributors to test cloud commands, UI streams, and `fault_injector` edge cases safely in Gazebo/ROS 2 before flashing physical boards.

---

## 2. Directory-by-Directory Guide (How to Fill It)

### Root Files
* `README.md`: High-level project vision, quick-start setup, and links to architecture docs.
* `.env.example`: Template of all required environment variables (broker URLs, DB credentials, API keys). Copy to `.env` locally; never commit real secrets.
* `.gitignore`: Configured to exclude build artifacts across all stacks (`node_modules/`, `build/`, `sdkconfig`, `install/`, `log/`, `.env`).

---

### `docs/` — Engineering & Architecture Knowledge Base
* **`docs/architecture/`**: High-level system design.
  * `system-overview.md`: End-to-end data flow from printer hardware to user browser.
  * `five-layer-architecture.md`: Breakdown of Physical, Edge/Control, Gateway/Supervisor, Cloud/Application, and Presentation layers.
  * `deployment-architecture.md`: Production topology (Vercel, Docker containers, MQTT brokers, cloud databases).
* **`docs/interfaces/`**: Human-readable explanations of boundaries.
  * `api-contracts.md`: REST/WebSocket usage guides and authentication flows.
  * `device-protocols.md`: Framing, baud rates, retries, and heartbeats between ESP32 ↔ Uno and ESP32 ↔ Cloud.
  * `hardware-interfaces.md`: Pinouts, UART/SPI/I2C wiring diagrams, sensor specs, and power budgets.
* **`docs/decisions/`**:
  * `decision-register.md`: Architecture Decision Records (ADRs). Whenever you choose a major library, protocol, or hardware trade-off, log *Context, Decision, and Consequences* here.

---

### `contracts/` — The Single Source of Truth
* **`contracts/api/openapi.yaml`**: Full REST API specification for `cloud-server` and `web-client`.
* **`contracts/schemas/`**: JSON Schema definitions for cross-layer payloads:
  * `telemetry.schema.json`: Periodic sensor/fan/thermal readings streamed from edge to cloud.
  * `printer-status.schema.json`: Current state machine snapshot of the printer.
  * `print-job.schema.json`: Job metadata, file references, and progress metrics.
  * `command.schema.json` & `acknowledgement.schema.json`: Request/response envelopes for remote actions (pause, abort, set temp).
* **`contracts/enums/`**: Shared constants (`printer-status.yaml`, `thermal-level.yaml`, `fan-level.yaml`, `shape-formation.yaml`) used to generate matching types in C headers and TypeScript enums.
* **`contracts/protocols/`**: Wire-level specifications (byte layouts, protobuf/cbor/JSON framing, topic hierarchies) split by link:
  * `cloud-edge/`: MQTT/WebSocket topics and QoS rules.
  * `esp32-uno/`: Serial/UART command framing and checksum rules.
  * `esp32-vision/`: Inter-chip protocol for frame triggers and shape-evaluation results.

---

### `apps/` — Cloud Backend & User Frontend

#### `apps/web-client/` (Frontend Dashboard)
* `src/app/`: App entry point, routing, global providers, and layout shells.
* `src/features/`: Vertical feature slices (`auth/`, `printer/`, `print-job/`, `health/`). Keep feature-specific hooks, state, and sub-components inside their own domain folder.
* `src/components/`: Reusable, domain-agnostic UI primitives (buttons, modals, charts, status badges).
* `src/services/`: Typed HTTP API clients generated or built from `contracts/api/openapi.yaml`.
* `src/streams/`: WebSocket / Server-Sent Events (SSE) listeners for live telemetry and camera alerts.
* `tests/`: Component and end-to-end UI tests.

#### `apps/cloud-server/` (Clean Architecture Backend)
* `src/domain/`: Pure business entities, value objects, and domain rules (`auth/`, `printer/`, `print-job/`, `health/`, `telemetry/`). **Zero external framework imports allowed here.**
* `src/application/`: Use cases and orchestration logic (e.g., `StartPrintJob`, `ProcessTelemetryReading`, `TriggerThermalAlert`).
* `src/infrastructure/`: Concrete adapters for external systems:
  * `persistence/`: Database repositories, migrations, and ORM models.
  * `device-gateway/`: MQTT broker client/handlers communicating with `esp32-main`.
  * `messaging/`: Internal event bus or job queues.
  * `storage/`: Object storage adapters (S3/MinIO) for print files and vision snapshots.
  * `security/`: JWT verification, password hashing, and device certificate validation.
* `src/interfaces/`: Inbound entry points:
  * `http/`: REST controllers, route definitions, and request validation middleware.
  * `streams/`: WebSocket gateways pushing real-time telemetry to `web-client`.
  * `workers/`: Background cron jobs and async queue consumers.
* `tests/`: Unit tests (domain/application) and integration tests (interfaces/infrastructure).

---

### `firmware/` — Embedded & Edge Software

#### `firmware/esp32-main/` (ESP-IDF Edge Supervisor)
* `main/app_main.c`: Boot sequence, FreeRTOS task initialization, and dependency wiring.
* `components/`: Modular ESP-IDF components (each with its own `CMakeLists.txt`, `include/`, and `src/`):
  * `supervisor/`: Top-level edge state machine coordinating sub-components.
  * `network_manager/`: Wi-Fi provisioning, reconnection backoff, and TLS/MQTT client management.
  * `printer_interface/`: UART driver implementing `contracts/protocols/esp32-uno/`.
  * `thermal_sensors/` & `fan_monitor/`: Local ambient/enclosure sensor polling and tachometer RPM monitoring.
  * `telemetry/`: Payload batching and serialization matching `telemetry.schema.json`.
  * `fault_manager/`: Local safety watchdogs, emergency stop triggers, and offline fault buffering.
* `CMakeLists.txt` & `sdkconfig.defaults`: Top-level ESP-IDF build configuration and default partition/RTOS settings.

#### `firmware/esp32-vision/` (ESP-IDF / Edge AI Camera Node)
* `main/`: Vision node entry point and task loop.
* `components/`:
  * `camera_driver/`: OV2640/OV5640 hardware initialization and DMA frame buffer management.
  * `image_capture/`: Frame preprocessing, lighting normalization, and snapshot storage.
  * `shape_evaluator/`: Defect detection / print-quality inference outputting `shape-formation.yaml` states.

#### `firmware/uno-controller/` (Real-Time Motion & Thermal Firmware)
* `src/controller/`: Main control loop, G-code/command parser, and state execution.
* `src/motion/`: Stepper motor pulse generation, acceleration profiles, and endstop homing.
* `src/thermal/`: PID heating loops, thermistor ADC reading, and thermal runaway protection.
* `src/communication/`: Lightweight serial framing parser talking to `esp32-main`.
* `tests/`: Host-based unit tests (e.g., Unity/PlatformIO native tests) for kinematics and PID math.

---

### `simulation/` — Digital Twin & Automated Verification
* `ros2_ws/src/`: ROS 2 packages mirroring physical subsystems:
  * `printer_description/`: URDF/Xacro kinematic models and meshes.
  * `printer_plant/`: Physics and thermal dynamics simulation of the printer bed/extruder.
  * `controller_emulator/`, `sensor_emulator/`, `vision_emulator/`: Software nodes mimicking real firmware interfaces over ROS topics/serial bridges.
  * `fault_injector/`: Chaos-testing node to simulate thermistor disconnects, fan stalls, or print spaghetti.
* `gazebo/`: World files (`worlds/`) and 3D assets (`models/`) for visual simulation.
* `scenarios/`: YAML/Python test definitions (e.g., *"Normal 2-hour print"*, *"Sudden fan failure at layer 10"*).
* `tests/`: Automated CI simulation test suites verifying system recovery and cloud alerting.

---

### `tools/` & `infra/` — Developer Experience & Operations
* **`tools/`**:
  * `code-generation/`: Scripts that read `contracts/` and auto-generate TypeScript interfaces, Python Pydantic models, and C header structs.
  * `protocol-testing/`: CLI simulators to send mock serial frames or MQTT packets without full hardware.
  * `development/`: One-command bootstrap scripts, linters, and serial log formatters.
* **`infra/`**:
  * `docker/`: `Dockerfile`s and `docker-compose.yml` for local cloud-server, MQTT broker, and database stacks.
  * `ci/`: GitHub Actions / GitLab CI pipelines running firmware builds, ROS tests, and schema checks.
  * `vercel/`: Deployment configuration and edge routing rules for `apps/web-client`.
  * `monitoring/`: Prometheus/Grafana dashboards, log aggregation configs, and alert rules.

---

## 3. Contributor Workflow Rules

1. **Start at the Contract:** If your feature changes data sent between components, open a PR modifying `contracts/` first.
2. **Run Codegen:** Run the scripts in `tools/code-generation/` so `apps/`, `firmware/`, and `simulation/` stay in sync.
3. **Respect Layer Boundaries:**
   * Do not import `infrastructure/` inside `apps/cloud-server/src/domain/`.
   * Do not put Wi-Fi/MQTT logic inside `firmware/uno-controller/`.
4. **Test in Simulation:** Any change to `fault_manager` or `shape_evaluator` logic must include a corresponding test case in `simulation/scenarios/`.
5. **Document Decisions:** Update `docs/decisions/decision-register.md` for any non-trivial architectural change.
