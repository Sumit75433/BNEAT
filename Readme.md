# Project BNEAT

**End-to-end flight software, 6-DOF supersonic trajectory simulation, Mach-gated EKF sensor fusion, and LoRa telemetry stack for a >30 km sounding rocket.**

[License](https://www.google.com/search?q=LICENSE)
[](#mission-envelope)
[](#repository-structure)

---

## Mission Envelope

- **Target Altitude:** >30 km ASL (~35–45 km nominal two-stage margin)
- **Flight Regime:** Supersonic (Mach 3.5–4.7), dual-deploy recovery (Drogue @ Apogee, Main @ 500 m AGL)
- **Recovery Zone:** Verified inside a 50 km isolated landing radius via 6-DOF Monte Carlo wind dispersion
- **Avionics Loop:** 100 Hz deterministic FSM + Mach- & altitude-gated Kalman Filter (immune to transonic shock spikes and >20 km MEMS barometer saturation)

## Repository Structure

```text
BNEAT/
├── BNEAT_ARCHITECTURE.md   # Frozen Interface Control Document (ICD) & state-machine spec
├── sim/
│   ├── atmosphere.py       # US Standard Atmosphere 1976 (0–86 km, 7 layers)
│   ├── trajectory_sim.py   # Fast RK4 2-DOF supersonic trajectory & thermal estimator
│   ├── six_dof.py          # 6-DOF quaternion rigid-body dynamics + NACA TN 4197 fin flutter solver
│   └── monte_carlo.py      # N-run 6-DOF wind/thrust/drag Monte Carlo dispersion & plotting suite
├── fsw/
│   ├── flight_computer.py  # 100 Hz reference Flight State Machine + hard-gated Altitude EKF
│   └── state_machine.hpp   # Zero-allocation C++20 embedded header (STM32 / Teensy / ESP32)
├── comms/
│   └── telemetry.py        # 36-byte BNEAT-TLM v1 binary codec (CRC-16-CCITT) + LoRa link budget
└── sitl/
    └── run_sitl.py         # End-to-end Software-in-the-Loop verification harness
```

## Quickstart

```bash
# 1. Run end-to-end SITL verification (noisy IMU + transonic baro spike + 25 km ceiling + CRC-16)
python3 -m sitl.run_sitl

# 2. Run single 6-DOF quaternion flight with jet-stream wind & fin flutter check
python3 -m sim.six_dof

# 3. Run 100-flight 6-DOF Monte Carlo dispersion campaign
python3 -m sim.monte_carlo --runs 100 --plot bneat_monte_carlo.png

# 4. Syntax-check embedded C++20 flight computer header
g++ -std=c++20 -fsyntax-only fsw/state_machine.hpp
```

## License

Licensed under the [Apache License 2.0](https://www.google.com/search?q=LICENSE).
