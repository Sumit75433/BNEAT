# PROJECT BNEAT

<h2 align="center">HIGH-ALTITUDE FLIGHT SOFTWARE & AEROSPACE SIMULATION</h2>

<p align="center">
  <strong>An integrated aerospace engineering platform for sounding-rocket simulation, embedded flight software, sensor fusion, and telemetry.</strong>
</p>

<p align="center">
  <a href="https://github.com/Sumit75433/BNEAT">
    <img src="https://img.shields.io/github/stars/Sumit75433/BNEAT?style=for-the-badge&logo=github&color=gold" alt="GitHub Stars">
  </a>
  <a href="https://github.com/Sumit75433/BNEAT/network/members">
    <img src="https://img.shields.io/github/forks/Sumit75433/BNEAT?style=for-the-badge&logo=github&color=blue" alt="GitHub Forks">
  </a>
  <a href="https://github.com/Sumit75433/BNEAT/blob/main/LICENSE">
    <img src="https://img.shields.io/github/license/Sumit75433/BNEAT?style=for-the-badge&color=green" alt="Apache 2.0 License">
  </a>
  <img src="https://img.shields.io/badge/Python-Simulation-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/C++-Embedded%20Systems-00599C?style=for-the-badge&logo=cplusplus&logoColor=white" alt="C++">
</p>

<p align="center">
  <code>FLIGHT DYNAMICS</code> ·
  <code>6-DOF SIMULATION</code> ·
  <code>FLIGHT SOFTWARE</code> ·
  <code>TELEMETRY</code> ·
  <code>SYSTEM VERIFICATION</code>
</p>

---

## 01 — PROJECT OVERVIEW

**BNEAT** is an open-source aerospace engineering project focused on the software and computational systems behind high-altitude sounding rockets.

It brings together multiple engineering disciplines in a modular environment, connecting flight-dynamics simulation, embedded avionics, sensor fusion, telemetry, and ground-station software.

The objective is to explore the complete software architecture of an aerospace system — from mathematical models of rocket motion to onboard data processing and ground-based mission monitoring.

Rather than developing isolated tools, BNEAT approaches the problem as an interconnected engineering system.

> **One system. Multiple engineering domains. A unified aerospace software architecture.**

---

## 02 — MISSION ENVELOPE

| Parameter | Design target |
|:---|:---|
| Mission class | Two-stage sounding rocket |
| Target altitude | Above 30 km ASL |
| Nominal altitude envelope | 35–45 km |
| Flight regime | Supersonic |
| Target Mach envelope | Mach 3.5–4.7 |
| Recovery architecture | Dual deployment |
| Drogue deployment | Apogee |
| Main deployment | 500 m AGL |
| Avionics execution target | 100 Hz |
| Recovery analysis | 6-DOF Monte Carlo simulation |

*These values represent project design and simulation targets. They are not independently verified flight-performance results.*

---

## 03 — CORE ENGINEERING SYSTEMS

### 3.1 — FLIGHT DYNAMICS & NUMERICAL SIMULATION

A computational environment for modelling rocket motion and analysing atmospheric flight.

- Six-degree-of-freedom rigid-body dynamics.
- Quaternion-based attitude representation.
- US Standard Atmosphere 1976 modelling.
- Aerodynamic force and moment modelling.
- Supersonic trajectory simulation.
- Monte Carlo trajectory analysis.
- Recovery dispersion analysis.

### 3.2 — FLIGHT SOFTWARE & AVIONICS

A modular flight-software architecture built around deterministic execution and mission-state management.

- Flight-state machine.
- Sensor acquisition and processing.
- Mach- and altitude-dependent logic.
- Kalman-filter-based sensor fusion.
- Flight-state monitoring.
- Fault detection and telemetry generation.

### 3.3 — EMBEDDED FIRMWARE

C++ firmware and hardware abstraction components for embedded flight-computer development.

- Inertial measurement processing.
- GNSS interface and navigation data.
- Barometric pressure sensing.
- Sensor-driver architecture.
- Embedded telemetry encoding.
- Hardware abstraction layer.

### 3.4 — COMMUNICATIONS & TELEMETRY

A binary telemetry architecture for transferring mission information between onboard and ground systems.

- BNEAT-TLM packet format.
- LoRa telemetry architecture.
- Binary packet encoding and decoding.
- Telemetry validation.
- Data logging and replay.
- Python/C++ protocol compatibility testing.

### 3.5 — GROUND STATION

Ground-side tools for reviewing, decoding, and monitoring mission information.

- Telemetry visualisation.
- Mission-data decoding.
- Serial communication interfaces.
- Flight-data replay.
- Data import and export.
- Mission monitoring interface.

### 3.6 — VERIFICATION & TESTING

A dedicated verification environment for investigating system behaviour and software reliability.

- Software-in-the-loop (SITL).
- Hardware-in-the-loop (HIL) interfaces.
- Fault-injection testing.
- Python/C++ parity testing.
- Telemetry protocol verification.
- Monte Carlo analysis.

---

## 04 — SYSTEM ARCHITECTURE

BNEAT is organised around interconnected engineering subsystems. The following diagram illustrates the conceptual relationship between its major components.

```mermaid
flowchart TB
    A["FLIGHT DYNAMICS & ATMOSPHERE"]
    B["TRAJECTORY SIMULATION"]
    C["FLIGHT SOFTWARE"]
    D["SENSOR FUSION & STATE ESTIMATION"]
    E["EMBEDDED FIRMWARE"]
    F["TELEMETRY SYSTEM"]
    G["GROUND STATION"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G

    H["SITL / HIL VERIFICATION"]
    I["FAULT INJECTION & MONTE CARLO"]

    H -.-> B
    H -.-> C
    H -.-> E
    I -.-> H
```

The architecture separates simulation, flight software, hardware-facing firmware, communications, and ground-side tooling to support modular development and testing.

---

## 05 — REPOSITORY STRUCTURE

```text
BNEAT/
│
├── .github/                  # Repository automation and workflows
│
├── comms/                    # Communications and telemetry
│
├── fsw/                      # Flight software and embedded firmware
│
├── gnd/                      # Ground station and mission tools
│
├── sim/                      # Flight dynamics and simulation
│
├── sitl/                     # SITL, HIL and verification
│
├── BNEAT_ARCHITECTURE.md     # System architecture documentation
│
├── LICENSE                   # Apache License 2.0
│
└── Readme.md                 # Project documentation
```

---

## 06 — ENGINEERING PRINCIPLES

BNEAT follows a set of principles that guide its design and development.

| Principle | Engineering objective |
|:---|:---|
| Physics first | Ground engineering models in mathematical and physical principles. |
| Modularity | Maintain clearly defined subsystem boundaries and interfaces. |
| Determinism | Design predictable software execution behaviour. |
| Verification | Test assumptions through simulation and repeatable validation. |
| Fault awareness | Expose failures instead of silently hiding them. |
| Transparency | Document limitations and distinguish tested functionality from intended capabilities. |

> Engineering is not just about making a system work. It is about understanding why it works, where it can fail, and how reliably it behaves.

---

## 07 — DEVELOPMENT & VERIFICATION

Aerospace software requires more than successful execution under nominal conditions.

BNEAT incorporates simulation and verification tools to examine system behaviour under different conditions, investigate edge cases, and identify potential failure modes.

The verification scope includes:

- Flight-software execution and state transitions.
- Sensor-data processing and fault handling.
- Telemetry packet integrity.
- Python and C++ implementation consistency.
- Simulation repeatability.
- Fault-injection scenarios.
- Mission-level statistical analysis.

Verification results should always be interpreted alongside their test conditions, assumptions, and limitations.

---

## 08 — PROJECT STATUS

**BNEAT is an evolving aerospace software and research project.**

Its development spans flight-dynamics simulation, embedded software, telemetry, ground systems, and verification infrastructure.

Capabilities demonstrated in software or simulation should not be confused with hardware qualification or successful real-world flight testing.

BNEAT is not certified flight hardware and is not represented as a flight-ready launch system. Real-world deployment requires appropriate independent engineering review, hardware validation, and safety verification.

---

## 09 — CONTRIBUTING

Contributions, technical discussions, bug reports, and improvements are welcome.

Areas of interest include:

- Aerospace simulation and numerical methods.
- Flight dynamics and control systems.
- Embedded C++ development.
- Sensor fusion and state estimation.
- Telemetry and communications.
- Software verification and testing.

Please use GitHub Issues to report problems and open Pull Requests for proposed improvements.

---

## 10 — LICENSE

BNEAT is distributed under the **Apache License 2.0**.

See the [LICENSE](LICENSE) file for the full license text.

---

<p align="center">
  <strong>BNEAT</strong>
  <br>
  <em>Exploring the intersection of aerospace engineering, physics, and software.</em>
  <br><br>
  <a href="https://github.com/Sumit75433/BNEAT">REPOSITORY</a>
  &nbsp; • &nbsp;
  <a href="https://github.com/Sumit75433/BNEAT/issues">ISSUES</a>
  &nbsp; • &nbsp;
  <a href="https://github.com/Sumit75433/BNEAT/blob/main/BNEAT_ARCHITECTURE.md">ARCHITECTURE</a>
</p>
