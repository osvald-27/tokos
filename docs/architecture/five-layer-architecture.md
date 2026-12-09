# Smart 3D Printer
## Five Layer Architecture: Folder Structure, Interfaces, Data Structures, OS Model and Execution Branches

**Status:** Draft 1, ready to start the build and the simulation
**Date:** 3 December 2026
**Sources:** `printer.md` (system design review), `architecture_1` (five layer definition and client APIs) and `CONTRIBUTOR_GUIDE.md` (the Tokos repository you built)

**Progress**

| Part | State |
|-|-|
| 0 Reading guide and findings | Done |
| 1 System as a whole | Done |
| 2 Folder structure | Rewritten for your Tokos tree |
| 3 Shared contracts | Done. Five enum files and the UNO protocol are now real files in `contracts/` |
| 4 to 8 The five layers in full detail | NOT written yet. This is the next piece of work. |
| 9 End to end scenarios | NOT written yet |
| 10 Simulation plan | Only the Gazebo slice exists, see `simulation/gazebo/README.md` |
| 11 and 12 Build order, loop audit | NOT written yet |

**Contents**

0. Reading guide and findings in the source files
1. The system as a whole
2. The Tokos folder structure and how the five layers map onto it
3. Shared contracts (the interfaces every layer agrees on)
4. Layer 1: Presentation
5. Layer 2: Application
6. Layer 3: Database
7. Layer 4: Network
8. Layer 5: Physical
9. End to end scenarios (every loop closed)
10. Simulation plan: ROS2, Gazebo, GNS3, Renode
11. Build order and decisions still open
12. Loop closure audit

# 0. Reading guide and findings in the source files

## 0.1 How each layer is described

Every layer section answers the same six questions, in the same order, so you can compare layers easily.

| Tag | Question |
|-|-|
| A | What are all the logical possibilities (the branches)? |
| B | What do the objects look like (attributes and methods)? |
| C | What data structures sit underneath (enum, struct, class, array stack, ring buffer, queue)? |
| D | How does the operating system manage it (thread, process, task, semaphore, lock)? |
| E | What does the operating system give it (file system, network, timers, memory)? |
| F | How does it connect to the other components (inheritance, pipeline, port, event)? |

There are three different "operating systems" in this project, and I name which one I mean each time:

| Where | Runs on | Concurrency unit |
|-|-|-|
| Client (laptop or phone) | Browser sandbox on the user's OS | Event loop, Web Workers, Web Locks |
| Cloud server | Linux (Kali for development, Docker in production) | Processes, asyncio tasks, thread pool, DB locks |
| Edge printer, ESP32 and ESP32-CAM | FreeRTOS inside ESP-IDF | Tasks, queues, semaphores, event groups |
| Edge printer, Arduino UNO | No OS (super loop and timer interrupts) | One loop plus interrupts |

## 0.2 Findings in your two files that need a decision

I read both files fully. These points are either ambiguous or would break at build time. I made a choice for each so the work can start, and every choice is easy to reverse. They are also listed as decisions in section 11.

1. **`check-print-progress-api` appears twice.** The first one is the progress stream. The second one asks the camera for the shape. I renamed the second one to `check-shape-api`. Nothing else changes.
2. **Hotend enum is written (H, M, L), the others (H, N, L).** I treated M as a typo for N (Normal). All three level enums use H, N, L. I added a fourth value U (Unknown) to each, because a dead sensor still needs an honest answer. A user must never see "Normal" when the sensor is broken.
3. **The 3% steps do not divide 100.** 33 steps reach 99%. So the packet carries the absolute percent (3, 6, ... 99) and the end of the stream is decided by the printer controller, not by reaching 100. This also matches `printer.md` section 5.4: completion comes from the controller, never from a number on the screen.
4. **"print-api sends the gcode to the ESP32".** The ESP32 sits behind a router and is only a network client, so the browser cannot reach it. The real path is client to cloud to ESP32 (the ESP32 pulls) to UNO. Also, the ESP32 cannot hold a whole gcode file (`printer.md` section 10). So gcode is delivered in chunks with checksums.
5. **"A blocking thread on the client".** A browser has one JavaScript thread, and blocking it freezes the page. On the client, "blocking" means one long open stream (Server-Sent Events) that the page awaits without freezing. The real blocking threads live on the server and on the ESP32.
6. **Vercel cannot hold a stream open for the whole print.** `printer.md` section 11.8 already says not to assume this. So the static web app can sit on Vercel, but the API and the progress stream run in a long-lived container.
7. **`delete-api` is ambiguous.** I assumed it deletes the user account. Deleting a print job gets its own call, `delete-job-api`.
8. **The UNO has one hardware serial port, shared with its USB chip, and it runs at 5 V while the ESP32 runs at 3.3 V.** The link needs a level shifter, and USB debugging and the ESP32 link cannot both use the same port at once.
9. **The UNO firmware is unknown (decision D01 in `printer.md`).** I put a `UnoLink` interface in front of it. For simulation I assume a Marlin-like line protocol (numbered lines, checksum, `ok`, `Resend`). If the real firmware is different, only the adapter changes.
10. **Two different passwords exist.** The printer password in `connect-to-printer-api` is a pairing secret that a human types. The ESP32 also needs its own device key to talk to the server. They are stored and used separately.

## 0.3 Words used in this document

| Word | Meaning |
|-|-|
| printerId | The human-facing name of a printer, used in `connect-to-printer-api` |
| device_id | The identity of the ESP32, used on the device channel |
| STATUS | The printer state sent to the user, computed by the server from shared flags |
| Level | H, N, L, U, the user-friendly reading of a measurement |
| Health state | HEALTHY, MIN_D, MAX_D, UNHEALTHY, the internal component state from `printer.md` |
| Port | An interface that a layer owns and another layer implements |
| Adapter | The code that implements a port against real technology |

# 1. The system as a whole

## 1.1 Three systems and five layers

The five layers cut across three systems. This table shows where each layer physically lives.

| Layer | Client (browser) | Cloud server | Edge printer |
|-|-|-|-|
| 1 Presentation | Pages, components, streams | Serves the static files | None |
| 2 Application | Session, request, progress controllers | Use cases, orchestrator, job and status logic | Printer FSM, health, faults, command validation |
| 3 Database | IndexedDB cache of last known status | PostgreSQL, object store, live state | NVS, telemetry ring, job journal, SD spool |
| 4 Network | fetch and Server-Sent Events | Gateway, device gateway, SSE hub, deployment | Wi-Fi manager, HTTPS client, UART links |
| 5 Physical | None | None | Printer, UNO, sensors, ESP32 drivers, ESP32-CAM |

## 1.2 The dependency rule

Layer 2 (Application) is the hub. It orchestrates the others. It decides what happens. The other layers do the work and report back.

```text
Layer 1 Presentation
        │  calls
        ▼
Layer 2 Application  ◄───────── events and callbacks flow back up
   │      │      │
   │      │      └──────────► Layer 5 Physical (through ports)
   │      └─────────────────► Layer 4 Network  (through ports)
   └────────────────────────► Layer 3 Database (through ports)

Also allowed: Layer 4 → Layer 5 (a transport reaches the hardware it carries)
```

Rules:

1. Layer 1 calls only Layer 2. It never calls `fetch` directly and never touches the database.
2. Layer 2 defines ports (interfaces). Layers 3, 4 and 5 implement them.
3. Layers 3, 4 and 5 never import Layer 2. They return results and raise events. Layer 2 subscribes. This is dependency inversion, and it is the reason the same application code can run on real hardware or on a simulator.
4. Layer 4 may use Layer 5, because a transport (UART, camera link) is wired to hardware.
5. The rule is enforced by tests. Your guide already says it for the cloud server (`domain/` must not import `infrastructure/`). The same kind of import test is added to each app.

## 1.3 The spine: one print, in one paragraph

The user drops a `.gcode` file and presses Print (Layer 1). The browser hashes and checks the file, then calls `print-api` (Layer 4, client to cloud). The cloud application validates the user and the printer state, stores the file (Layer 3), creates a job, and queues a `PRINT_START` command for the printer (Layer 2 and 4). The ESP32 receives the command by long-poll, validates it, pulls the gcode in chunks (Layer 4), and feeds the UNO line by line (Layer 5). The UNO prints. The ESP32 reads sensors, evaluates health, and reports flags and progress. The server turns flags into STATUS, turns progress into 3% packets, and pushes them to the open stream in the browser. The stream ends when the controller says COMPLETED, or the user stops, or the camera says the print is malformed, or a fault or a lost printer ends it. Section 9 walks every one of these endings.

# 2. The Tokos folder structure and how the five layers map onto it

## 2.1 What you built

Your tree is organised by what gets deployed (`apps/`, `firmware/`, `simulation/`), with `contracts/` as the shared source of truth. That is a good choice. It means the five layers are not folders. They are a way of reading the tree. This section is the key to that reading.

```text
tokos/
├── apps/
│   ├── cloud-server/src/{domain, application, infrastructure, interfaces}   (clean architecture)
│   └── web-client/src/{app, components, features, services, streams}
├── contracts/{api, enums, protocols/{cloud-edge, esp32-uno, esp32-vision}, schemas}
├── firmware/
│   ├── esp32-main/components/{supervisor, network_manager, printer_interface,
│   │                          thermal_sensors, fan_monitor, telemetry, fault_manager}
│   ├── esp32-vision/components/{camera_driver, image_capture, shape_evaluator}
│   └── uno-controller/src/{controller, motion, thermal, communication}
├── simulation/{gazebo, ros2_ws/src/{controller_emulator, fault_injector, printer_description,
│                printer_plant, sensor_emulator, vision_emulator}, scenarios, tests}
├── infra/{ci, docker, monitoring, vercel}
├── tools/{code-generation, development, protocol-testing}
└── docs/{architecture, decisions, interfaces}
```

## 2.2 Two different lists of "five layers"

Your two documents name the layers differently. This needs one decision before `docs/architecture/five-layer-architecture.md` is finalised.

| `architecture_1` (what you wrote in this chat) | `CONTRIBUTOR_GUIDE.md` |
|-|-|
| 1 Presentation | Presentation |
| 2 Application (manages Client, Cloud, Edge) | Cloud/Application |
| 3 Database | (inside Cloud/Application) |
| 4 Network (protocol, IoT, pipelines, delivery, scaling, deployment) | Gateway/Supervisor (the ESP32) |
| 5 Physical (printer, edge computing, vision) | Physical and Edge/Control |

They describe the same system from two angles. `architecture_1` slices by concern (what a piece of code is for). The guide slices by hardware tier (where it runs). This document keeps the `architecture_1` list as the logical layers, because that is the list you asked me to work with, and uses the Tokos folders as the places where those layers live. If you prefer the guide's list, only the headings change. The content of every layer stays.

## 2.3 Where each layer lives in the Tokos tree

| Layer | Client | Cloud server | Edge printer |
|-|-|-|-|
| 1 Presentation | `apps/web-client/src/app`, `components`, `features/*` (screens and widgets), `streams` (display side) | `interfaces/http` serves the built files (or Vercel serves them) | None |
| 2 Application | `apps/web-client/src/features/*` (controllers, state), `services` | `apps/cloud-server/src/application` (use cases) and `src/domain` (entities, state machines, STATUS function) | `firmware/esp32-main/components/supervisor`, `fault_manager`, plus the command validator and health logic (see gaps in 2.4) |
| 3 Database | Browser cache (IndexedDB) inside `features/*` | `src/infrastructure/persistence` (PostgreSQL), `src/infrastructure/storage` (object store for gcode and snapshots) | `fault_manager` (offline fault buffering) and `telemetry` (batching). A proper storage component is missing, see 2.4. |
| 4 Network | `apps/web-client/src/services` (HTTP), `streams` (stream transport) | `src/interfaces/http`, `src/interfaces/streams`, `src/infrastructure/device-gateway`, `messaging`, `security`; `infra/docker`, `infra/vercel` | `firmware/esp32-main/components/network_manager` (Wi-Fi, TLS, MQTT), `printer_interface` (UART to UNO); `contracts/protocols/*` defines every wire |
| 5 Physical | None | None | `firmware/uno-controller` (motion, thermal, communication), `firmware/esp32-vision` (camera and shape evaluation), `firmware/esp32-main/components/thermal_sensors`, `fan_monitor`; wiring in `docs/interfaces/hardware-interfaces.md` |

Cross-cutting, not in any layer: `contracts/`, `simulation/`, `tools/`, `infra/ci`, `infra/monitoring`.

Your cloud server already follows the dependency rule from section 1.2. `domain` and `application` are the hub. `infrastructure` holds the adapters for Layers 3 and 4. `interfaces` is the inbound edge of Layer 4. The ports (interfaces) that `application` needs live next to the use cases, and `infrastructure` implements them.

## 2.4 Where the Tokos structure and my first draft disagree

| Topic | My first draft | Tokos | What I recommend |
|-|-|-|-|
| Folder organisation | One folder per layer | One folder per deployable | Keep Tokos. Read the layers through the table in 2.3. |
| Cloud to edge transport | HTTPS long poll for commands | `contracts/protocols/cloud-edge` says MQTT or WebSocket | Use MQTT for control (commands, acks, events, telemetry) and HTTPS for bulk gcode, see below. The message envelope in 3.5 does not change. |
| Presence of the printer | Heartbeat timeout in the STATUS function | MQTT gives a Last Will message | Use both. The Last Will announces a clean loss fast. The heartbeat timeout catches a half open connection. |
| Edge persistence | `nvs_store`, `telemetry_ring`, `job_journal`, `spool_store` components | Only `fault_manager` and `telemetry` | Add one component, `firmware/esp32-main/components/storage`, holding those four jobs behind one interface. |
| Edge application logic | Printer state machine, health evaluator, command validator, job streamer | Only `supervisor` and `fault_manager` | Add `printer_fsm`, `health_eval`, `cmd_validator`, `job_streamer` components, or document that `supervisor` contains them. |
| State machines | `contracts/state_machines/` | No such folder | Put the printer and job state tables in `contracts/schemas/printer-status.schema.json` and the enum files, and generate the table from them. |
| Enums | One `enums.yaml` | One file per enum in `contracts/enums/` | Keep Tokos. Done for five enums, see 2.5. |
| Simulation launch | A bringup folder | No bringup package | Launch lives in `printer_description` for now (ADR-004). |

**MQTT for control and HTTPS for the file.** MQTT is a good fit for small, ordered messages with delivery guarantees. It is a poor fit for sending a multi megabyte gcode file to a device with limited memory. So the control plane is MQTT (commands, acks, progress, faults, telemetry) and the data plane is HTTPS. A `PRINT_START` command carries a short lived download address from the object store, the file size, its SHA-256 and the chunk size. The ESP32 pulls the file in chunks with HTTP range requests. Pulling gives natural flow control: the ESP32 asks only when it has room. Suggested topics: `tokos/<device_id>/cmd`, `ack`, `telemetry`, `event`, `presence`. This needs your confirmation (new decision D22 in section 11).

## 2.5 What was added to your tree in this session

All new files are in the zip. Nothing you already had was changed.

| Path | What it is |
|-|-|
| `contracts/enums/printer-status.yaml`, `thermal-level.yaml`, `fan-level.yaml`, `shape-formation.yaml` | The four enums from your guide, with the values from section 3.1 |
| `contracts/enums/fault-kind.yaml`, `contracts/schemas/sim-fault.schema.json` | The simulation fault contract |
| `contracts/protocols/esp32-uno/uno-line-protocol.md` | The assumed UART protocol (section 3.7) |
| `simulation/gazebo/models/tokos_printer`, `worlds/printer_lab.sdf`, `config/bridge.yaml`, `README.md` | The Gazebo model, world, ROS bridge and how to run it |
| `simulation/ros2_ws/src/printer_plant`, `sensor_emulator`, `controller_emulator`, `fault_injector`, `printer_description` | Five ROS 2 packages (the `vision_emulator` folder is left empty for the next slice) |
| `simulation/scenarios/*.yaml`, `warmup_and_square.gcode` | Six scenarios and a demo job |
| `simulation/tests/` | 33 tests that run without ROS |
| `tools/protocol-testing/uno_host.py` | ESP32 stand-in that streams gcode to the emulator |
| `infra/docker/sim.Dockerfile`, `sim.compose.yml` | The simulation container |
| `docs/decisions/decision-register.md` | ADR-001 to ADR-006 |

Enums still to add under `contracts/enums/`: `health-state`, `progress-end`, `severity`, `command-type`, `ack-kind`, `job-state` (all defined in section 3.1).

# 3. Shared contracts (the interfaces every layer agrees on)

These are defined once in `contracts/` and generated into every language. Every layer section below refers back to them.

## 3.1 Enums

| Enum | Values | Used by | Notes |
|-|-|-|-|
| `STATUS` | OFF, H_CHECK, IDLE, INIT, PRINTING, PAUSED, FAULT, COMPLETED, FAILED, CANCELED, plus server-only OFFLINE and UNKNOWN | All APIs | The first ten come from `printer.md` 6.1. OFFLINE means "the server has not heard from the printer". UNKNOWN means "the server never knew". |
| `HotendTemp` | H, N, L, U | fullcheck-api | High, Normal, Low, Unknown |
| `BedTemp` | H, N, L, U | fullcheck-api | Same meaning |
| `FanSpeed` | H, N, L, U | fullcheck-api | Same meaning |
| `ShapeFormation` | M, S, U | check-shape-api | Malformed, Shaped properly, Unknown (camera cannot judge) |
| `HealthState` | HEALTHY, MIN_D, MAX_D, UNHEALTHY | Edge only, plus fault events | Internal. The user sees Levels, not this. |
| `ProgressEnd` | COMPLETED, STOPPED, MALFORMED, FAULT, PRINTER_OFFLINE, AUTH_LOST, SERVER_SHUTDOWN, CLIENT_CLOSED | Progress stream | The reason a stream dies. Your three reasons are the first three. The rest close the cases you did not list. |
| `Severity` | INFO, WARNING, RECOVERABLE, CRITICAL | Fault events | From `printer.md` 13.3. Separate from HealthState and STATUS. |
| `CommandType` | PRINT_START, STOP, PAUSE, RESUME, FULLCHECK, SHAPE_CHECK, ACK_TERMINAL, SET_CONFIG | Command channel | Closed list. Anything else is rejected. |
| `AckKind` | ACCEPTED, REJECTED, DONE, FAILED | Command channel | REJECTED carries a reason code. |
| `JobState` | CREATED, UPLOADED, VALIDATED, ASSIGNED, SENT, ACCEPTED, RUNNING, PAUSED, COMPLETED, FAILED, CANCELED, EXPIRED | Cloud only | The server's view of one job. Separate from STATUS. |

Why Levels and HealthState are both kept: a Level is a position ("is the hotend too hot right now"). A HealthState is a verdict over time ("has it been wrong for too long"). A hotend can be Level H for one second and still HEALTHY. The user sees the Level. The fault logic uses the HealthState. Section 5.4 gives the exact link between them.

## 3.2 The shared flag word

Your definition says STATUS is built from flags that the server and the ESP32 network module share. This is that flag word. It is 16 bits, so it fits in a FreeRTOS event group (which has 24 usable bits) and in one small JSON number.

| Bit | Flag | Written by | Meaning |
|-|-|-|-|
| 0 | `POWER_ON` | ESP32 | The printer is powered and the ESP32 is running |
| 1 | `HCHECK_RUNNING` | ESP32 | Startup health check in progress |
| 2 | `HCHECK_PASSED` | ESP32 | Last startup health check passed |
| 3 | `JOB_ACCEPTED` | ESP32 | A job was accepted and is being initialised |
| 4 | `JOB_STARTED` | ESP32 | UNO confirmed it is executing the job |
| 5 | `PAUSED` | ESP32 | Execution is intentionally suspended |
| 6 | `FAULT` | ESP32 | A qualifying fault is active |
| 7 | `DONE` | ESP32 | UNO confirmed completion |
| 8 | `FAILED` | ESP32 | Startup or the job failed |
| 9 | `CANCELED` | ESP32 | UNO confirmed cancellation |
| 10 | `MALFORMED` | ESP32 | The camera judged the print malformed (a reason bit, not a state) |
| 11 | `SAFETY_LATCH` | ESP32 | The hardware safety chain tripped (emergency stop or thermal cutoff seen on a read-only input) |
| 12 | `UNO_LINK_OK` | ESP32 | The UNO answers |
| 13 | `CAM_LINK_OK` | ESP32 | The camera controller answers |
| 14 | `WIFI_UP` | ESP32 | Associated and has an IP address |
| 15 | `CLOUD_OK` | ESP32 | DNS and the backend answered a probe |

The server adds one value of its own that is never sent by the printer: `last_seen` (time of the last message). From it the server decides whether the printer is online.

## 3.3 The STATUS function

STATUS is a pure function. The same flags always give the same STATUS. The server runs it. The ESP32 runs the same code (generated from the same contract) so the two never disagree.

```text
status(flags, last_seen, now, stale_after):

  if now - last_seen > stale_after   → OFFLINE        (server view only)
  if not POWER_ON                    → OFF
  if FAULT or SAFETY_LATCH           → FAULT
  if FAILED                          → FAILED
  if DONE                            → COMPLETED
  if CANCELED                        → CANCELED
  if PAUSED                          → PAUSED
  if JOB_STARTED                     → PRINTING
  if JOB_ACCEPTED                    → INIT
  if HCHECK_RUNNING                  → H_CHECK
  if HCHECK_PASSED                   → IDLE
  otherwise                          → UNKNOWN
```

The order is the precedence. FAULT beats everything below it, because a faulted printer that also has JOB_STARTED set must show FAULT.

A printer that is OFFLINE during a print is not necessarily stopped. By `printer.md` 9.4 the printer keeps printing locally when the Internet drops. So the server stores the last known STATUS and shows it as "OFFLINE, last known PRINTING". The user must be told this clearly.

## 3.4 How the flags are cleared (no dead states)

A terminal STATUS (COMPLETED, FAILED, CANCELED) must not stay forever, otherwise the next print is blocked. The rule:

1. The printer enters the terminal state and sets the flag.
2. The terminal state is held until **one** of these happens: the user dismisses it (`ACK_TERMINAL` command, sent automatically when the user opens the print page again), or a hold timer expires (default proposal: 10 minutes, configurable).
3. The ESP32 then clears DONE, FAILED, CANCELED, MALFORMED, JOB_ACCEPTED, JOB_STARTED, PAUSED and returns to IDLE. For CANCELED, `printer.md` also requires the UNO to confirm the cancel procedure finished first.
4. FAULT is cleared only by the fault policy (section 5.4), never by a timer and never by a plain remote restart for CRITICAL faults.

## 3.5 Identity, time and the message envelope

| Item | Rule |
|-|-|
| `printerId` | Human-facing, printed on the printer, used for pairing |
| `device_id` | Unique per ESP32, never typed by a human |
| `job_id`, `command_id`, `msg_id` | UUIDs, created by the side that creates the object |
| Time on the API | `TIMESTAMP` is always server time in UTC milliseconds. The client never invents it. |
| Time on the device | Monotonic milliseconds from boot, plus epoch time when SNTP has synced. Each message carries a flag `time_synced`. |
| Sequence | `seq` is a per-device, per-direction counter that only grows. Used for deduplication and gap detection. |

Every device message (both directions) has this envelope:

```json
{
  "schema_version": 1,
  "device_id": "printer-001",
  "msg_id": "uuid",
  "seq": 1024,
  "ts": 1790000000000,
  "time_synced": true,
  "type": "telemetry",
  "ttl_ms": 30000,
  "payload": {},
  "mac": "hmac-sha256 over the canonical bytes"
}
```

`ttl_ms` is the command expiry from `printer.md` section 14. `mac` protects integrity of commands even if TLS is terminated early by a proxy in the middle.

## 3.6 Error codes the client can receive

| HTTP | Name | Meaning | Where it appears |
|-|-|-|-|
| 400 | `MALFORMED_REQUEST` | Body or parameters do not match the schema | All |
| 401 | `NOT_AUTHENTICATED` | No session or session expired | All except login, signup |
| 403 | `NOT_AUTHORIZED` | Logged in, but not the owner of this printer | printer APIs |
| 404 | `NOT_FOUND` | Printer or job does not exist (or is hidden from this user) | printer APIs |
| 409 | `STATE_CONFLICT` | The action is not allowed in the current STATUS. The body carries the STATUS. | print, stop |
| 410 | `COMMAND_EXPIRED` | The command waited too long and was dropped | print, stop |
| 413 | `FILE_TOO_LARGE` | Over the configured size limit | print |
| 422 | `GCODE_INVALID` | File failed validation. The body carries the first bad line number. | print |
| 423 | `PRINTER_BUSY` | Another action is in flight for this printer | print, stop, fullcheck |
| 429 | `RATE_LIMITED` | Too many attempts. Carries `Retry-After`. | login, pairing, all |
| 502 | `DEVICE_ERROR` | The printer answered with an error | printer APIs |
| 503 | `PRINTER_OFFLINE` | The printer is not reachable | printer APIs |
| 504 | `DEVICE_TIMEOUT` | The printer did not answer in time. **The outcome is unknown.** | printer APIs |

The 504 case needs special care. The command may or may not have reached the printer. The client must not blindly resend. It must first ask for the current STATUS, then decide (section 4.3).

## 3.7 The UART contract (ESP32 to UNO), assumed until D01 is closed

The UNO firmware is not known yet. This is the assumed default for simulation and the first draft of the adapter. The capability model below makes the rest of the system survive a different firmware.

| Feature | Assumed behavior |
|-|-|
| Line format | `N<line> <command>*<checksum>` ending with newline |
| Normal reply | `ok` after the command is accepted into the UNO planner |
| Reject | `Resend: <line>` or `Error: <text>` |
| Temperature query | `M105`, reply like `T:205.4 /205.0 B:60.2 /60.0` |
| Position query | `M114` |
| Capability query | `M115` (used at H_CHECK to fill the capability set) |
| Pause / cancel request | Commands chosen after reading the real firmware |
| Silent period | If no reply in `uno_timeout`, the link is considered lost |

**Capability set** discovered at H_CHECK: `{has_temp_report, has_pos_report, has_line_numbers, has_checksum, has_pause, has_cancel, has_target_report, planner_depth}`. If a capability is missing, the matching feature turns off and the matching Level becomes U. That is how the system degrades instead of crashing.
