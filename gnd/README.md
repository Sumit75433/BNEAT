# Project BNEAT — Ground Station (`gnd/`)

Phase 3 Mission Control & live `BNEAT-TLM v1` binary telemetry stack for `Sumit75433/BNEAT`.

## Files
- `gnd/mission_control.html` — Self-contained interactive Ground Station dashboard (3D trajectory viewer, 50 km recovery zone GPS radar, Altitude/Mach/LoRa Link Margin charts, 10-state FSM timeline, raw 36-byte hex & CRC-16-CCITT frame inspector, `.tlm` import/export).
- `gnd/decoder.py` — Production Python 3 `BNEAT-TLM v1` stream parser (`0xEA 0xB4` sync word, `<HHIBBfffhiiHH` 36-byte struct, `CRC-16-CCITT 0x1021 / 0xFFFF`, UDP receiver, `.tlm`/CSV logger).
- `gnd/replay_sim.py` — Generates realistic two-stage >30 km flight telemetry as real 36-byte `BNEAT-TLM v1` binary logs (`.tlm`) and streams over UDP.

## Quickstart
```bash
# 1. Generate a sample binary .tlm flight log (loadable directly into mission_control.html)
python3 -m gnd.replay_sim --out flight_sample.tlm

# 2. Decode and verify all 36-byte CRC-16 frames from the binary log
python3 -m gnd.decoder --file flight_sample.tlm --save-csv flight_sample.csv

# 3. Live UDP loopback test (run in two terminals)
python3 -m gnd.decoder --udp-port 5005 --save-tlm live_capture.tlm
python3 -m gnd.replay_sim --stream --speed 10 --udp-port 5005
```
