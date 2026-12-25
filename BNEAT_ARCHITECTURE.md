# Project BNEAT — Systems & Software Architecture (v1.0)

**Mission Objective:** Design, simulate, and verify the complete non-hardware engineering stack (physics simulation, GNC, embedded flight software, telemetry protocol, ground station, and SITL test harness) for **BNEAT**, a supersonic sounding rocket targeting an apogee **> 30 km above sea level (ASL)** within a 50 km isolated recovery radius.

---

## 1. Mission Envelope & Design Drivers

Reaching >30 km ASL (~98,400+ ft) places BNEAT deep in the stratosphere (~99% of atmospheric mass below the vehicle). This drives four core software and systems requirements:

| Parameter | Target Envelope | Software / Architecture Impact |
| :--- | :--- | :--- |
| **Target Apogee** | 32–45 km ASL (>30 km margin) | Standard MEMS barometers saturate/lose accuracy above ~20–25 km; apogee detection must rely on IMU + EKF sensor fusion. |
| **Peak Velocity** | Mach 3.4 – 4.8 | Transonic shock waves (Mach 0.8–1.3) cause false barometric spikes; EKF hard-gates barometer during transonic passage and above 20 km. |
| **Fin Flutter Margin** | $\ge 1.25\times$ | Verified across 6-DOF Monte Carlo dispersions using NACA TN 4197 composite fin model. |
| **Peak Dynamic Pressure (Max-Q)** | 200 – 400 kPa | Structural & fin-flutter margins must be verified across Monte Carlo wind dispersions. |
| **Slant Range (Telemetry)** | 40 – 55 km | Requires compact binary framing, CRC-16 integrity, and high-SF LoRa link budget (>15 dB fade margin). |
| **Recovery Profile** | Dual-Deploy (Drogue @ Apogee, Main @ 500 m AGL) | Keeps downrange drift well inside the 50 km isolated recovery zone while guaranteeing soft touchdown (<7 m/s). |


---

## 2. Repository & Subsystem Architecture

```text
bneat/
├── BNEAT_ARCHITECTURE.md       # Master systems & interface specification
├── sim/
│   ├── atmosphere.py           # US Standard Atmosphere 1976 (0–86 km, 7 layers)
│   └── trajectory_sim.py       # RK4 supersonic 2-stage/1-stage 2-DOF trajectory & thermal model
├── fsw/
│   ├── flight_computer.py      # 100 Hz Flight State Machine + Mach-gated Altitude EKF (Python ref)
│   └── state_machine.hpp       # Zero-allocation C++20 embedded FSM header (STM32/Teensy/ESP32)
├── comms/
│   └── telemetry.py            # 36-byte binary packet codec (CRC-16-CCITT) + LoRa link budget
└── sitl/
    └── run_sitl.py             # End-to-end Software-in-the-Loop test harness with sensor noise
```

### Dataflow Pipeline

```text
[Physics Sim (RK4)] ──► [Sensor Noise & Transonic Baro Model]
                                    │
                                    ▼ (100 Hz)
                     [FSW: Altitude EKF + State Machine]
                       ├──► Pyro Commands (Stage Sep, Drogue, Main)
                       └──► [Binary Telemetry Codec (36 B + CRC-16)]
                                    │
                                    ▼ (LoRa RF Link)
                        [Ground Station & Post-Flight Audit]
```

---

## 3. Flight Software (FSW) State Machine

The flight computer runs a deterministic **100 Hz (10 ms)** control loop with strict monotonic state progression and safety lockouts:

| State | Entry Condition | Primary Actions | Safety Guards |
| :--- | :--- | :--- | :--- |
| `PAD_IDLE` | Power-on self-test (POST) pass | Calibrate gyro/accel bias, log ground pressure $P_0$, wait for arming | Pyro channels hardware- and software-inhibited |
| `ARMED` | Explicit arm command + continuity OK | High-rate ring buffer logging, watch for liftoff | Launch detect requires $a_z > 3.5\text{ g}$ sustained for $\ge 50\text{ ms}$ |
| `BOOST_S1` | Sustained liftoff acceleration | Track booster burn, gate baro during transonic | Minimum burn timer (1.5 s) before burnout check |
| `COAST_S1` | $a_z < 0.2\text{ g}$ after min burn (2-stage) | Wait coast delay, verify tilt $< 20^\circ$, fire S2 ignition | Tilt-angle lockout prevents off-axis sustainer ignition |
| `BOOST_S2` | S2 ignition confirmed ($a_z > 2.5\text{ g}$) | Track sustainer burn, Mach/altitude-gate barometer | Aero-heating & Max-Q telemetry flagging |
| `COAST` | Sustainer burnout ($a_z < 0.2\text{ g}$) | Pure IMU+EKF vertical velocity tracking toward apogee | Baro hard-gated above 20 km or Mach 0.75–1.35 |
| `APOGEE` | EKF $v_z \le 0$ for $\ge 150\text{ ms}$ | Fire redundant Drogue CH1 & CH2 | Lockout prevents early deployment during thrust tail-off |
| `DROGUE_DESCENT` | Drogue fired | Monitor descent rate, re-lock baro below 20 km | Main deployment inhibited above 500 m AGL |
| `MAIN_DESCENT` | Altitude $\le 500\text{ m}$ AGL (baro + EKF consensus) | Fire redundant Main CH1 & CH2 | Backup baro-only trigger if EKF diverges |
| `LANDED` | $|v_z| < 1.0\text{ m/s}$ and AGL $< 25\text{ m}$ for 0.5 s | Flush flash logs, switch radio to low-power GPS beacon | Disarm all pyro channels |

---

## 4. Sensor Fusion (Mach- & Altitude-Gated EKF)

A 2-state vertical Kalman Filter estimates $\mathbf{x}_k = [h_k, v_{z,k}]^T$ at $\Delta t = 0.01\text{ s}$:

- **Prediction (IMU):** Propagates altitude and vertical velocity using Earth-frame vertical acceleration $a_z$.
- **Measurement Update (Barometer):** Converts static pressure $P$ to geometric altitude via US Standard Atmosphere 1976.
- **Hard Gating (Critical for >30 km):**
  - **Transonic Lockout:** When estimated Mach $M \in [0.75, 1.35]$, barometer updates are skipped completely so shock-wave pressure spikes never corrupt velocity or trigger false apogee.
  - **Stratospheric Ceiling:** Above 20 km ASL (or $P < 5.5\text{ kPa}$), barometer updates are skipped so a saturated MEMS sensor cannot drag EKF velocity negative before true apogee; the filter re-locks smoothly below 20 km during drogue descent.

---

## 5. Telemetry Binary Protocol (`BNEAT-TLM v1`)

Every downlink packet is a fixed **36-byte** little-endian binary frame designed for long-range LoRa links:

| Offset | Size (B) | Type | Field | Units / Notes |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 2 | `uint16` | `sync` | Fixed `0xB4EA` |
| 2 | 2 | `uint16` | `seq` | Monotonic packet counter |
| 4 | 4 | `uint32` | `mission_ms` | Milliseconds since liftoff |
| 8 | 1 | `uint8` | `state` | Flight state enum (0–9) |
| 9 | 1 | `uint8` | `flags` | Bitmask: `bit 0=BARO_GATED, bit 1=S2_IGN, bit 2=DROGUE, bit 3=MAIN, bit 4=GPS_FIX, bit 5=ARMED, bit 6=SENSOR_FAULT` |
| 10 | 4 | `float32` | `alt_m` | EKF altitude ASL (m) |
| 14 | 4 | `float32` | `vel_z_mps` | EKF vertical velocity (m/s) |
| 18 | 4 | `float32` | `accel_z_g` | Filtered vertical acceleration (g) |
| 22 | 2 | `int16` | `mach_x100` | Mach number $\times 100$ |
| 24 | 4 | `int32` | `lat_e7` | GPS latitude $\times 10^7$ |
| 28 | 4 | `int32` | `lon_e7` | GPS longitude $\times 10^7$ |
| 32 | 2 | `uint16` | `vbat_mv` | Avionics battery voltage (mV) |
| 34 | 2 | `uint16` | `crc16` | CRC-16-CCITT (`0x1021`, init `0xFFFF`) over bytes 0..33 |

---

## 6. Multi-Model AI Workflow Split

Keep `BNEAT_ARCHITECTURE.md` and `comms/telemetry.py` as the frozen Interface Control Document (ICD) across :

1. **Physics & Aero (`sim/`):** Upgrade from 2-DOF to full 6-DOF quaternion rigid-body dynamics, fin flutter velocity solver, and 1,000-run Monte Carlo wind dispersion inside the 50 km recovery radius.
2. **Embedded Firmware (`fsw/`):** Port `state_machine.hpp` + EKF to STM32H7 / Teensy 4.1 C++20 with DMA SPI drivers (ICM-42688-P + MS5611/BMP390 + u-blox MAX-M10S) and redundant dual-channel pyro drivers.
3. **Ground Station (`gnd/`):** Build a live telemetry dashboard consuming the 36-byte `BNEAT-TLM v1` stream over serial/UDP with real-time altitude/Mach plots and recovery GPS map.
4. **Verification & Adversarial Audit (`sitl/`):** Inject fault scenarios (stuck barometer, 15° off-nominal tilt, stage-2 ignition failure, RF packet loss) and verify zero catastrophic failure modes.
