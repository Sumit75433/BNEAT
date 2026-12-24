"""Project BNEAT Phase 5 — 100 Hz Hardware-in-the-Loop (HIL) Bridge.

Streams 6-DOF sensor frames to a physical MCU (USB/UART) or native HIL binary,
verifies returning 36-byte BNEAT-TLM v1 packets via gnd/decoder.py, and optionally
forwards them over UDP + saves a .tlm log for gnd/mission_control.html.

Usage:
    # Dry-run against compiled C++20 HIL binary:
    g++ -std=c++20 -O2 -DBNEAT_HIL_MODE fsw/firmware/main_fsw.cpp -o /tmp/bneat_hil
    python3 -m sitl.hil_bridge --hil-bin /tmp/bneat_hil --out hil_flight.tlm

    # Live bench MCU over USB serial:
    python3 -m sitl.hil_bridge --port /dev/ttyACM0 --baud 921600 --udp-port 5005
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import socket
import subprocess
import time
from typing import Optional

from gnd.decoder import SyncStreamParser
from sitl.fault_injection import FaultSpec, FaultType, run_closed_loop_6dof_fault

LAUNCH_LAT_E7 = 269124000
LAUNCH_LON_E7 = 709120000


def run_hil_subprocess(hil_bin: Path, out_tlm: Optional[Path], udp_host: str, udp_port: Optional[int]) -> None:
    tr = run_closed_loop_6dof_fault(
        "hil_nominal_6dof",
        [FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0)],
    )
    payload = "\n".join(
        f"{s.t_s:.6f},{s.accel_z_mps2:.6f},{s.pressure_pa:.3f},{s.tilt_deg:.4f},{LAUNCH_LAT_E7},{LAUNCH_LON_E7}"
        for s in tr.samples
    ) + "\n"

    proc = subprocess.run([str(hil_bin)], input=payload.encode("ascii"), capture_output=True, check=True)
    raw = proc.stdout

    parser = SyncStreamParser()
    pkts = parser.feed(raw)
    assert parser.rx_ok > 50, f"Too few HIL packets decoded: {parser.rx_ok}"
    assert parser.crc_errors == 0, f"HIL CRC errors: {parser.crc_errors}"

    if out_tlm:
        out_tlm.write_bytes(raw)
        print(f"[HIL] Saved {len(pkts)} verified BNEAT-TLM v1 frames to {out_tlm}")

    if udp_port:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for p in pkts:
            sock.sendto(p.pack(), (udp_host, udp_port))
        sock.close()

    peak_km = max(p.alt_m for p in pkts) / 1000.0
    states = sorted({p.state_name for p in pkts})
    print(f"[HIL PASS] RX={parser.rx_ok} | CRC_Err={parser.crc_errors} | Peak={peak_km:.2f} km | States={states}")


def run_hil_serial(port: str, baud: int, out_tlm: Optional[Path], udp_host: str, udp_port: Optional[int]) -> None:
    import serial  # pyserial (only required when talking to a physical bench MCU)

    tr = run_closed_loop_6dof_fault("hil_serial_6dof", [FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0)])
    parser = SyncStreamParser()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if udp_port else None
    raw_log = bytearray()

    with serial.Serial(port, baud, timeout=0.005) as ser:
        print(f"[HIL] Streaming {len(tr.samples)} ticks at 100 Hz to {port} @ {baud}...")
        for s in tr.samples:
            t0 = time.perf_counter()
            line = f"{s.t_s:.6f},{s.accel_z_mps2:.6f},{s.pressure_pa:.3f},{s.tilt_deg:.4f},{LAUNCH_LAT_E7},{LAUNCH_LON_E7}\n"
            ser.write(line.encode("ascii"))
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                raw_log.extend(chunk)
                for p in parser.feed(chunk):
                    if sock and udp_port:
                        sock.sendto(p.pack(), (udp_host, udp_port))
            rem = 0.01 - (time.perf_counter() - t0)
            if rem > 0:
                time.sleep(rem)

    if sock:
        sock.close()
    if out_tlm:
        out_tlm.write_bytes(bytes(raw_log))
    print(f"[HIL SERIAL DONE] RX={parser.rx_ok} | CRC_Err={parser.crc_errors} | Dropped={parser.dropped_packets}")


def main() -> None:
    ap = argparse.ArgumentParser(description="Project BNEAT Phase 5 HIL Bridge")
    ap.add_argument("--hil-bin", type=Path, help="Path to compiled native HIL binary")
    ap.add_argument("--port", type=str, help="Physical MCU serial port (e.g. /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--out", type=Path, default=None, help="Save returning .tlm binary log")
    ap.add_argument("--udp-host", default="127.0.0.1")
    ap.add_argument("--udp-port", type=int, default=None)
    args = ap.parse_args()

    if args.hil_bin:
        run_hil_subprocess(args.hil_bin, args.out, args.udp_host, args.udp_port)
    elif args.port:
        run_hil_serial(args.port, args.baud, args.out, args.udp_host, args.udp_port)
    else:
        ap.error("Specify either --hil-bin or --port")


if __name__ == "__main__":
    main()
