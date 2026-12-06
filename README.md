# Tokos

**An Intelligent, Connected, and Extensible 3D Printing System**

Tokos is a cyber-physical systems engineering project developed for the **2026 Huawei ICT Academy Competition**. The project aims to transform a conventional 3D printer into an intelligent, connected, observable, and remotely manageable printing system.

The system combines embedded computing, computer networking, software engineering, mechanical engineering, computer vision, and cloud infrastructure. It connects the physical printer to an edge computing architecture and a cloud-based management platform while preserving local control of critical printing operations.

Tokos is also intended to evolve beyond conventional 3D printing. A future development direction is to introduce material recycling capabilities, allowing the printer to become part of a broader material reuse and sustainable manufacturing system.

---

## Project Team

**Project Supervisor**

Dr Nkemeni Valery

**Engineering Team**

| Member | Discipline | Responsibility |
|---|---|---|
| BISSONG OSWALD TAMBE | Computer Network Engineering Undergraduate | Network architecture, infrastructure, IoT connectivity, edge-cloud communication, and system integration |
| FORSUH COURAG | Mechanical and Mechatronics Engineering Undergraduate | Mechanical printer design, physical construction, mechatronics, and future recycling integration |
| EKANE NGOH PRINCE WILLIAM | Computer Software Engineering Undergraduate | Software architecture, application development, backend services, and system software |

The project brings together three engineering disciplines. Each member contributes to a distinct part of the system while working toward a common integrated design.

---

## System Overview

Tokos is organized around the interaction between the physical printer, embedded controllers, network infrastructure, cloud services, and operator interface.

### 1. Physical Printing System

The physical printer is the foundation of Tokos. It consists of the mechanical structure, motion system, extrusion assembly, heating elements, cooling system, and associated sensors.

The mechanical design and construction are led by Forsuh Courag.

The system is designed to monitor important physical parameters, including:

- Hotend and heated-bed temperatures.
- Cooling fan operation.
- Motion system behavior.
- Printer operating state.
- Mechanical and thermal faults.

The physical printer remains responsible for the actual manufacturing process.

### 2. Main Embedded Controller: ESP32

The main ESP32 acts as the printer's edge supervisor and IoT gateway.

Its responsibilities include:

- Acquiring sensor measurements.
- Monitoring printer component health.
- Evaluating abnormal operating conditions.
- Managing fault notifications.
- Communicating with the printer controller.
- Managing network connectivity.
- Sending telemetry to cloud services.
- Processing authorized remote commands.

The ESP32 provides an independent monitoring and communication layer around the existing printer control system.

### 3. Printer Controller: Arduino UNO

The Arduino UNO provides the existing printer control interface.

It is responsible for the printer's low-level control functions, subject to the capabilities of its installed firmware. These include motion and actuator control.

The ESP32 communicates with this controller through a defined interface. This separation keeps network operations and cloud communication outside the critical motion-control path.

Local safety mechanisms must remain effective independently of Internet connectivity.

### 4. Computer Vision: ESP32-CAM

The vision subsystem provides visual observation of the printing process.

A dedicated camera-enabled ESP32 is intended to capture images of the print and support local image processing.

Its development direction includes:

- Print observation.
- Shape and geometry evaluation.
- Detection of visible printing abnormalities.
- Reporting visual faults to the main ESP32.

The objective is to perform relevant processing at the edge rather than depending entirely on continuous cloud video processing.

### 5. Cloud Platform and Web Application

The cloud platform provides remote visibility and management.

The backend is responsible for receiving telemetry, managing printer information, maintaining print-job records, handling device communication, and processing authorized commands.

The web application provides the operator with access to:

- Printer status and availability.
- Temperature and component health.
- Print-job information.
- Fault notifications.
- Visual inspection results.
- Remote printer-management operations.

The cloud platform complements local printer operation. Loss of Internet connectivity must not prevent the local controller from maintaining safe printer operation.

### 6. Digital Twin and Simulation

Tokos uses ROS 2 and Gazebo as engineering tools for developing and testing system behavior before physical integration.

The simulation environment is intended to represent the printer's mechanical behavior, sensors, controller interfaces, and relevant operating conditions.

It supports:

- Testing communication interfaces.
- Evaluating system behavior.
- Simulating printer operating states.
- Injecting faults.
- Testing monitoring and fault-management logic.
- Validating software integration before hardware deployment.

The digital twin provides a controlled environment for experimentation. It complements physical testing rather than replacing it.

---

## System Architecture

Tokos follows a five-layer architectural model:

1. **Presentation Layer:** Web interface and operator interaction.
2. **Application Layer:** Business logic, orchestration, printer management, and fault handling.
3. **Database Layer:** Persistent storage of device information, telemetry, print jobs, and system records.
4. **Network Layer:** Communication between cloud services, edge devices, and printer controllers.
5. **Physical Layer:** Mechanical printer, sensors, actuators, and embedded hardware.

These layers describe the logical responsibilities of the system. The repository organizes implementation around deployable units and shared contracts rather than creating separate top-level directories for each architectural layer.

The architecture emphasizes clear interfaces, controlled communication, independent subsystem responsibilities, and safe operation during network failures.

---

## Future Development: Material Recycling

An important future direction for Tokos is the development of a recycling-enabled 3D printer.

Led by the mechanical and mechatronics engineering work, this extension will explore how discarded or failed prints and suitable plastic waste can be processed into reusable printing material.

The intended development direction includes:

- Plastic waste collection and preparation.
- Material shredding and processing.
- Filament production.
- Material quality monitoring.
- Integration with the printing system.

This extension will introduce additional mechanical, thermal, electrical, and software requirements. It will be developed as an extension of the existing printer platform rather than assumed to be part of the current implementation.

The long-term objective is to connect digital manufacturing with material reuse.

---

## Repository Structure

The repository is organized around the system's deployable components and shared engineering resources.

```text
tokos/
├── apps/
│   ├── cloud-server/
│   └── web-client/
│
├── contracts/
│   ├── api/
│   ├── enums/
│   ├── protocols/
│   └── schemas/
│
├── docs/
│   ├── architecture/
│   ├── decisions/
│   └── interfaces/
│
├── firmware/
│   ├── esp32-main/
│   ├── esp32-vision/
│   └── uno-controller/
│
├── infra/
│   ├── ci/
│   ├── docker/
│   ├── monitoring/
│   └── vercel/
│
├── simulation/
│   ├── gazebo/
│   ├── ros2_ws/
│   ├── scenarios/
│   └── tests/
│
└── tools/
    ├── code-generation/
    ├── development/
    └── protocol-testing/
```

### Directory Responsibilities

| Directory | Purpose |
|---|---|
| `apps/` | Cloud backend and web application |
| `contracts/` | Shared data schemas, API definitions, and communication protocols |
| `docs/` | Architecture documentation, engineering decisions, and interface specifications |
| `firmware/` | Embedded software for the main ESP32, vision ESP32, and Arduino UNO |
| `infra/` | Deployment, containerization, CI, and monitoring configuration |
| `simulation/` | Gazebo models, ROS 2 packages, test scenarios, and simulation environments |
| `tools/` | Development utilities, code generation, and protocol testing |

---

## Engineering Principles

Tokos is being developed around the following principles:

- **Local autonomy:** Critical printer operations must remain independent of cloud availability.
- **Separation of responsibilities:** Each controller and software subsystem has a defined role.
- **Interoperability:** Hardware and software communicate through documented interfaces and shared contracts.
- **Observability:** The system should expose enough information to understand printer health and behavior.
- **Fault management:** Abnormal conditions should be detected, classified, and handled through defined policies.
- **Simulation before integration:** Software behavior and communication interfaces should be tested before deployment to physical hardware.
- **Extensibility:** The architecture should accommodate future capabilities, including material recycling.

---

## Development Status

Tokos is an evolving engineering project. Its architecture, embedded firmware, simulation environment, communication interfaces, and application components are developed incrementally.

The repository represents the engineering workspace for these components. The presence of an architectural component or planned subsystem does not necessarily mean that it has been completed or validated on physical hardware.

---

## Competition

**2026 Huawei ICT Academy Competition**

**Project:** Tokos

**Supervisor:** Dr Nkemeni Valery

**Team:** 
- BISSONG OSWALD TAMBE, Computer Network Engineering
- FORSUH COURAG, Mechanical and Mechatronics Engineering
- EKANE NGOH PRINCE WILLIAM, Computer Software Engineering

**Project Direction:** Intelligent 3D Printing, IoT Integration, Digital Manufacturing, and Future Material Recycling.
