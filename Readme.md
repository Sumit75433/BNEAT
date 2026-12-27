# PROJECT BNEAT

<h2 align="center">HIGH-ALTITUDE FLIGHT SOFTWARE, GNC & AEROSPACE SIMULATION</h2>

<p align="center">
  <strong>A full-stack aerospace engineering platform spanning 6-DOF supersonic flight dynamics, active GNC, autonomous FDIR, zero-allocation C++20 Cortex-M7 firmware, CCSDS authenticated telemetry, and mission-critical ground control.</strong>
</p>

<p align="center">
  <a href="https://github.com/Sumit75433/BNEAT/actions/workflows/ci.yml">
    <img src="https://img.shields.io/github/actions/workflow/status/Sumit75433/BNEAT/ci.yml?style=for-the-badge&logo=githubactions&logoColor=white&label=CI%20%2F%20HIL%20%2F%20ARM-M7" alt="CI Status">
  </a>
  <a href="https://github.com/Sumit75433/BNEAT">
    <img src="https://img.shields.io/github/stars/Sumit75433/BNEAT?style=for-the-badge&logo=github&color=gold" alt="GitHub Stars">
  </a>
  <a href="https://github.com/Sumit75433/BNEAT/blob/main/LICENSE">
    <img src="https://img.shields.io/github/license/Sumit75433/BNEAT?style=for-the-badge&color=green" alt="Apache 2.0 License">
  </a>
  <img src="https://img.shields.io/badge/C++20-Zero--Alloc%20FSW-00599C?style=for-the-badge&logo=cplusplus&logoColor=white" alt="C++20">
  <img src="https://img.shields.io/badge/ARM-Cortex--M7-0091BD?style=for-the-badge&logo=arm&logoColor=white" alt="ARM Cortex-M7">
  <img src="https://img.shields.io/badge/Python-3.12%20Sim%20%26%20HIL-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.12">
</p>

<p align="center">
  <code>6-DOF SUPERSONIC SIM</code> ·
  <code>ACTIVE GNC & TVC</code> ·
  <code>TMR FDIR</code> ·
  <code>CORTEX-M7 RTOS</code> ·
  <code>CCSDS AEAD COMMS</code> ·
  <code>RSO / TPI GROUND CONTROL</code>
</p>

---
#PLEASE READ SECURITY.md 
---

## 01 — PROJECT OVERVIEW

**BNEAT** is an open-source aerospace software and systems-engineering stack built around a two-stage, Mach 4+ sounding rocket mission.

Rather than treating simulation, avionics, and ground tools as isolated scripts, BNEAT connects the entire vertical slice of a flight system—from **high-fidelity supersonic aerodynamics and hardware sensor physics** down to **zero-allocation C++20 flight software**, **Cortex-M7 cross-compilation**, **CCSDS-compliant encrypted dual-link telemetry**, and **Two-Person Integrity (TPI) ground command & range safety**.

> **One unified architecture. From 6-DOF trajectory physics to bare-metal Cortex-M7 execution and Range Safety.**

---

## 02 — MISSION ENVELOPE

| Parameter | Design Target |
|:---|:---|
| Mission class | Two-stage sounding rocket |
| Target altitude | > 30 km ASL (nominal 35–45 km) |
| Flight regime | Supersonic (Mach 3.5–4.7) |
| Recovery architecture | Dual deployment (Drogue @ Apogee, Main @ 500 m AGL) |
| Flight computer target | ARM Cortex-M7 (Teensy 4.1 / STM32H7) @ 100 Hz |
| Telemetry & Command | CCSDS 133.0-B-2 + Encrypt-then-MAC (866 MHz LoRa / S-Band failover) |
| Verification | SITL, 100 Hz Native HIL, Fault Injection & 6-DOF Monte Carlo |

*These values represent project design and simulation targets. They are not independently verified flight-performance results.*

---

## 03 — CORE ENGINEERING SYSTEMS

### 3.1 — FLIGHT DYNAMICS, HIGH-FIDELITY AERO & HARDWARE MODELS (`sim/`)

- **6-DOF Rigid-Body Dynamics:** Quaternion attitude propagation, US Standard Atmosphere 1976, supersonic trajectory simulation, and Monte Carlo recovery dispersion.
- **High-Fidelity Supersonic Aerodynamics (`aero_model.py`):** $C^0$-continuous Mach/Reynolds drag decomposition (compressible turbulent skin friction, transonic/supersonic wave drag, power-on/off base drag, AoA induced drag), Barrowman + supersonic Ackeret CP shift with exact trapezoidal MAC, and aerodynamic damping ($C_{mq}, C_{lp}$).
- **Integrated Hardware Physics (`hardware_models.py`):** Altitude-compensated solid motor thrust curves (impulse- and mass-normalized), ICM-42688-P IMU (thermal drift, misalignment, signed 16-bit ADC quantization & rail clipping), MS5611 barometer (transonic static-port shock error & stratospheric floor), and 2S LiPo pyro bus sag + parachute inflation ramps.

### 3.2 — NAVIGATION, ACTIVE GNC & AUTONOMOUS FDIR (`fsw/gnc/`, `fsw/fdir/`)

- **Fault-Tolerant Hybrid Navigation (`hybrid_nav.hpp`):** 3D ENU INS/GNSS/Baro Hybrid EKF with vertical accelerometer bias estimation, independent position & velocity Mahalanobis $\chi^2$ innovation gating, and controlled multi-fix GNSS reacquisition.
- **Active Guidance & Closed-Loop TVC (`guidance_control.hpp`):** Smooth ascent pitch-over program, closed-form **ZEM/ZEV** fuel-optimal powered-descent guidance, and gain-scheduled TVC PID control with $\pm 8^\circ$ gimbal saturation and $120^\circ/\text{s}$ actuator slew-rate limiting.
- **Real-Time FDIR (`fdir_manager.hpp`):** Triple Modular Redundancy (TMR) mid-value sensor voting with overflow-safe averaging, overlapping-pair median selection, automatic outlier isolation, stage-2 inhibit, and saturating fault-latching abort triggers.

### 3.3 — EMBEDDED FIRMWARE & DETERMINISTIC RTOS (`fsw/firmware/`)

- **Zero-Allocation C++20 Flight Stack:** Compiles cleanly with `-fno-exceptions -fno-rtti -Wall -Wextra -Werror` for **ARM Cortex-M7** (`arm-none-eabi-g++`).
- **Deterministic RT Scheduler (`rt_scheduler.hpp`):** Static-priority rate-monotonic task scheduler with wrap-safe 32-bit microsecond timing, per-task WCET tracking, and deadline-miss counters.
- **Drivers & Logging:** Attitude estimator, binary telemetry codec, SX1262 LoRa driver, blackbox flight recorder, and native 100 Hz HIL mode (`main_fsw.cpp`).

### 3.4 — CCSDS AUTHENTICATED COMMUNICATIONS (`comms/`)

- **CCSDS 133.0-B-2 Space Packets (`ccsds_secure_link.py`):** Big-endian 6-byte Primary Header framing with strict 65,536-byte length-field enforcement.
- **Authenticated Encryption:** Encrypt-then-MAC (SHA-256 CTR keystream + 16-byte HMAC-SHA256 tag with Associated Data) protecting both telemetry (TM) and telecommands (TC).
- **Redundant Link Manager:** Automatic failover from Primary 866 MHz LoRa to Secondary S-Band/Iridium based on link margin and consecutive packet loss.

### 3.5 — MISSION-CRITICAL GROUND STATION (`gnd/`)

- **Command Authorization (`command_auth.py`):** Role-Based Access Control (`FLIGHT_DIRECTOR`, `RANGE_SAFETY_OFFICER`, `AVIONICS_LEAD`), **Two-Person Integrity (TPI)** for hazardous commands (`ARM_PYRO`, `LAUNCH_ENABLE`), immutable request views, session-salted unique nonces, and anti-replay protection.
- **Range Safety Officer Interface (`range_safety.py`):** Real-time ballistic Instantaneous Impact Point (IIP) prediction, 50 km keep-in perimeter & circular keep-out geofences, and fail-safe Flight Termination System (FTS) gating.
- **Mission Planner (`mission_planner.py`):** Automated Go/No-Go Launch Commit Criteria (LCC) validation and weathercocking-compensated rail elevation planning.
- **Mission Control GUI (`mission_control.html`):** Browser-based 3D attitude/trajectory dashboard with `.tlm` binary replay and live **Web Serial API** USB/LoRa receiver streaming.

---

## 04 — SYSTEM ARCHITECTURE

```mermaid
flowchart TB
    subgraph SIM["Simulation & Physics (Python)"]
        A["6-DOF Dynamics & US76 Atmosphere"]
        B["Hi-Fi Aero & Hardware Models"]
        A --> B
    end

    subgraph FSW["Onboard Flight Software (C++20 / Cortex-M7)"]
        C["Hybrid INS/GNSS/Baro Nav"]
        D["Active Guidance (ZEM/ZEV) & TVC PID"]
        E["TMR FDIR & Flight State Machine"]
        F["Deterministic RT Scheduler & HAL"]
        C --> D --> F
        C --> E --> F
    end

    subgraph COMMS["Secure Comms"]
        G["CCSDS 133.0-B-2 + AEAD + Dual-Link Failover"]
    end

    subgraph GND["Ground Control & Range Safety"]
        H["Mission Control GUI (Web Serial & Replay)"]
        I["TPI Command Auth & Encrypted TC Uplink"]
        J["RSO Ballistic IIP / FTS & LCC Mission Planner"]
    end

    B --> C
    F <--> G
    G <--> H
    G <--> I
    G --> J

    K["CI / SITL / 100 Hz Native HIL / Fault Injection"]
    K -.-> B
    K -.-> F
    K -.-> G
    K -.-> I
```

---

## 05 — REPOSITORY STRUCTURE

```text
BNEAT/
├── .github/workflows/
│   └── ci.yml                          # Full-stack CI: C++20 headers, pytest, 100 Hz HIL & ARM Cortex-M7 build
├── comms/
│   └── ccsds_secure_link.py            # CCSDS 133.0-B-2 framing, Encrypt-then-MAC & dual-link failover
├── fsw/
│   ├── state_machine.hpp               # Flight phase state machine & pyro sequencing
│   ├── gnc/
│   │   ├── hybrid_nav.hpp              # 3D INS/GNSS/Baro EKF + Mahalanobis gating & reacquisition
│   │   └── guidance_control.hpp        # Ascent pitch, ZEM/ZEV powered descent & gain-scheduled TVC PID
│   ├── fdir/
│   │   └── fdir_manager.hpp            # TMR sensor voter, outlier isolation & autonomous recovery actions
│   └── firmware/
│       ├── rt_scheduler.hpp            # Deterministic static-priority RT scheduler (WCET & deadlines)
│       ├── attitude_estimator.hpp      # Onboard quaternion attitude estimator
│       ├── telemetry_codec.hpp         # Binary BNEAT-TLM encoder/decoder + CRC-16-CCITT
│       ├── sx1262_lora.hpp             # SX1262 LoRa radio driver
│       ├── blackbox_logger.hpp         # Onboard flash telemetry logger
│       └── main_fsw.cpp                # Flight firmware entry point & native HIL loop
├── gnd/
│   ├── command_auth.py                 # RBAC, Two-Person Integrity (TPI) & encrypted CCSDS TC uplink
│   ├── range_safety.py                 # Real-time ballistic IIP predictor, geofences & FTS gating
│   ├── mission_planner.py              # Go/No-Go Launch Commit Criteria (LCC) & rail wind compensation
│   └── mission_control.html            # Live Web Serial & .tlm replay 3D Mission Control dashboard
├── sim/
│   ├── atmosphere.py                   # US Standard Atmosphere 1976
│   ├── six_dof.py                      # 6-DOF supersonic trajectory & Monte Carlo engine
│   ├── aero_model.py                   # Mach/Reynolds drag decomposition & Barrowman/supersonic CP shift
│   └── hardware_models.py              # Altitude-compensated motor, ICM-42688-P, MS5611 & LiPo/pyro models
├── sitl/
│   ├── run_sitl.py                     # Baseline SITL runner
│   ├── hil_bridge.py                   # 100 Hz Python-to-C++ native HIL bridge
│   ├── fault_injection.py              # Sensor & flight-computer fault injection suite
│   ├── test_cpp_parity.py              # Python vs. C++ bit-exact telemetry & state parity tests
│   ├── test_verification_suite.py      # Core flight-envelope verification
│   ├── test_hifi_models.py             # Phase 6 aero & hardware physics tests
│   ├── test_phase7_fullstack.py        # Phase 7 C++20 GNC, FDIR, RTOS & CCSDS security tests
│   └── test_phase8_ground_control.py   # Phase 8 TPI auth, RSO/FTS & mission planner tests
├── BNEAT_ARCHITECTURE.md               # Detailed system architecture documentation
└── LICENSE                             # Apache License 2.0
```

---

## 06 — QUICK START & VERIFICATION

Run the full simulation, C++20 verification, and native HIL stack locally:

```bash
# 1. Install Python dependencies
pip install numpy matplotlib pytest

# 2. Run baseline SITL & 6-DOF trajectory simulation
python3 -m sitl.run_sitl
python3 -m sim.six_dof

# 3. Run all verification suites (Fault Injection, Parity, Aero/HW, GNC/FDIR/RTOS, CCSDS & Ground Control)
pytest -v \
  sitl/fault_injection.py \
  sitl/test_cpp_parity.py \
  sitl/test_verification_suite.py \
  sitl/test_hifi_models.py \
  sitl/test_phase7_fullstack.py \
  sitl/test_phase8_ground_control.py

# 4. Build and run the 100 Hz native C++20 HIL loop
g++ -std=c++20 -O2 -Wall -Wextra -Werror -DBNEAT_HIL_MODE fsw/firmware/main_fsw.cpp -o /tmp/bneat_hil
python3 -m sitl.hil_bridge --hil-bin /tmp/bneat_hil

# 5. Cross-compile for ARM Cortex-M7 (Teensy 4.1 / STM32H7)
arm-none-eabi-g++ -std=c++20 -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard \
  -Wall -Wextra -Werror -fno-exceptions -fno-rtti -Os -c \
  fsw/firmware/main_fsw.cpp -o /tmp/main_fsw_m7.o
```

---

## 07 — ENGINEERING PRINCIPLES

| Principle | Engineering Objective |
|:---|:---|
| **Physics first** | Ground models in analytical aerodynamics, propulsion, and sensor physics. |
| **Determinism** | Zero dynamic allocation in flight code with explicit WCET and deadline tracking. |
| **Defense in depth** | Pair Mahalanobis gating, TMR voting, TPI command auth, and fail-safe RSO geofences. |
| **Bit-exact parity** | Continuously verify Python simulation models against compiled C++20 flight code. |
| **Transparency** | Clearly distinguish software/simulation validation from flight-certified hardware. |

---

## 08 — PROJECT STATUS & DISCLAIMER

**BNEAT is an active aerospace software, simulation, and systems-engineering platform.**

All eight core architecture phases are implemented and verified in automated CI (including strict C++20 header compilation, ARM Cortex-M7 cross-compilation, native HIL, and full pytest coverage).

*BNEAT is not certified flight hardware and is not represented as a flight-ready launch system. Real-world deployment requires independent engineering review, bench hardware qualification, and range safety certification.*

---

## 09 — LICENSE

Distributed under the **Apache License 2.0**. See [LICENSE](LICENSE) for full details.

---

<p align="center">
  <strong>PROJECT BNEAT</strong><br>
  <em>Exploring the intersection of aerospace engineering, physics, and deterministic software.</em><br><br>
  <a href="https://github.com/Sumit75433/BNEAT">REPOSITORY</a>
  &nbsp; • &nbsp;
  <a href="https://github.com/Sumit75433/BNEAT/actions">CI PIPELINE</a>
  &nbsp; • &nbsp;
  <a href="https://github.com/Sumit75433/BNEAT/blob/main/BNEAT_ARCHITECTURE.md">ARCHITECTURE</a>
</p>
