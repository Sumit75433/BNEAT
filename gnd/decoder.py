"""Project BNEAT Ground Station — BNEAT-TLM v1 Stream Decoder & UDP/Serial Receiver.

Matches comms/telemetry.py verbatim:
  - Sync Word: 0xB4EA (little-endian wire bytes: 0xEA 0xB4)
  - Struct Format: <HHIBBfffhiiHH (36 bytes)
  - CRC-16-CCITT: poly=0x1021, init=0xFFFF, MSB-first, no final XOR
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import struct
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterator, Optional

SYNC_WORD = 0xB4EA
SYNC_BYTES = b"\xea\xb4"
PACKET_FMT = "<HHIBBfffhiiHH"
BODY_FMT = "<HHIBBfffhiiH"
PACKET_SIZE = struct.calcsize(PACKET_FMT)
assert PACKET_SIZE == 36

FLIGHT_STATE_NAMES = {
    0: "PAD_IDLE",
    1: "ARMED",
    2: "BOOST_S1",
    3: "COAST_S1",
    4: "BOOST_S2",
    5: "COAST",
    6: "APOGEE",
    7: "DROGUE_DESCENT",
    8: "MAIN_DESCENT",
    9: "LANDED",
}


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF, MSB-first, no final XOR)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def lora_link_budget(
    slant_range_km: float,
    freq_mhz: float = 866.0,
    tx_power_dbm: float = 22.0,
    tx_gain_dbi: float = 2.0,
    rx_gain_dbi: float = 9.0,
    cable_losses_db: float = 3.0,
    rx_sensitivity_dbm: float = -134.0,
) -> dict:
    """Compute 866 MHz LoRa link budget (mirrors comms/telemetry.py)."""
    r_km = max(0.05, slant_range_km)
    fspl_db = 32.44 + 20.0 * math.log10(r_km) + 20.0 * math.log10(freq_mhz)
    rx_power_dbm = tx_power_dbm + tx_gain_dbi + rx_gain_dbi - cable_losses_db - fspl_db
    fade_margin_db = rx_power_dbm - rx_sensitivity_dbm
    return {
        "slant_range_km": round(r_km, 3),
        "fspl_db": round(fspl_db, 2),
        "rx_power_dbm": round(rx_power_dbm, 2),
        "fade_margin_db": round(fade_margin_db, 2),
        "link_ok": fade_margin_db >= 15.0,
    }


@dataclass
class DecodedPacket:
    seq: int
    mission_ms: int
    state: int
    state_name: str
    flags: int
    alt_m: float
    vel_z_mps: float
    accel_z_g: float
    mach: float
    lat_deg: float
    lon_deg: float
    vbat_mv: int
    rx_crc: int

    def pack(self) -> bytes:
        body = struct.pack(
            BODY_FMT,
            SYNC_WORD,
            self.seq & 0xFFFF,
            self.mission_ms & 0xFFFFFFFF,
            self.state & 0xFF,
            self.flags & 0xFF,
            float(self.alt_m),
            float(self.vel_z_mps),
            float(self.accel_z_g),
            int(round(self.mach * 100.0)),
            int(round(self.lat_deg * 1e7)),
            int(round(self.lon_deg * 1e7)),
            self.vbat_mv & 0xFFFF,
        )
        return body + struct.pack("<H", crc16_ccitt(body))


def unpack_packet(raw: bytes) -> DecodedPacket:
    """Unpack and CRC-verify a single 36-byte BNEAT-TLM v1 packet."""
    if len(raw) != PACKET_SIZE:
        raise ValueError(f"Expected {PACKET_SIZE} bytes, got {len(raw)}")
    sync, seq, ms, state, flags, alt, vel, acc, mach_x100, lat_e7, lon_e7, vbat, rx_crc = struct.unpack(
        PACKET_FMT, raw
    )
    if sync != SYNC_WORD:
        raise ValueError(f"Invalid sync word: 0x{sync:04X} (expected 0x{SYNC_WORD:04X})")
    calc_crc = crc16_ccitt(raw[:-2])
    if rx_crc != calc_crc:
        raise ValueError(f"CRC-16 mismatch: rx=0x{rx_crc:04X} calc=0x{calc_crc:04X}")
    return DecodedPacket(
        seq=seq,
        mission_ms=ms,
        state=state,
        state_name=FLIGHT_STATE_NAMES.get(state, f"UNKNOWN_{state}"),
        flags=flags,
        alt_m=alt,
        vel_z_mps=vel,
        accel_z_g=acc,
        mach=mach_x100 / 100.0,
        lat_deg=lat_e7 / 1e7,
        lon_deg=lon_e7 / 1e7,
        vbat_mv=vbat,
        rx_crc=rx_crc,
    )


class SyncStreamParser:
    """Byte-stream framing engine that re-syncs on 0xEA 0xB4 and validates CRC-16-CCITT."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.rx_ok = 0
        self.crc_errors = 0
        self.dropped_packets = 0
        self._last_seq: Optional[int] = None

    def feed(self, chunk: bytes) -> list[DecodedPacket]:
        self._buf.extend(chunk)
        packets: list[DecodedPacket] = []

        while len(self._buf) >= PACKET_SIZE:
            idx = self._buf.find(SYNC_BYTES)
            if idx == -1:
                # Retain trailing byte in case it is 0xEA
                del self._buf[:-1]
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < PACKET_SIZE:
                break

            frame = bytes(self._buf[:PACKET_SIZE])
            try:
                pkt = unpack_packet(frame)
                self.rx_ok += 1
                if self._last_seq is not None:
                    expected = (self._last_seq + 1) & 0xFFFF
                    if pkt.seq != expected:
                        gap = (pkt.seq - expected) & 0xFFFF
                        if gap < 1000:
                            self.dropped_packets += gap
                self._last_seq = pkt.seq
                packets.append(pkt)
                del self._buf[:PACKET_SIZE]
            except ValueError:
                self.crc_errors += 1
                # Advance past false sync byte and keep scanning
                del self._buf[:1]

        return packets


def decode_tlm_file(path: Path) -> list[DecodedPacket]:
    parser = SyncStreamParser()
    return parser.feed(path.read_bytes())


def listen_udp(host: str, port: int, log_tlm: Optional[Path] = None, log_csv: Optional[Path] = None) -> None:
    """Listen for 36-byte BNEAT-TLM v1 frames on UDP and print live telemetry."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    parser = SyncStreamParser()
    print(f"[BNEAT GND] Listening on udp://{host}:{port} (Ctrl+C to stop)")

    tlm_fh = log_tlm.open("wb") if log_tlm else None
    csv_fh = log_csv.open("w", newline="", encoding="utf-8") if log_csv else None
    csv_writer = None
    if csv_fh:
        csv_writer = csv.DictWriter(csv_fh, fieldnames=list(DecodedPacket.__dataclass_fields__.keys()))
        csv_writer.writeheader()

    try:
        while True:
            data, _ = sock.recvfrom(4096)
            for pkt in parser.feed(data):
                if tlm_fh:
                    tlm_fh.write(pkt.pack())
                if csv_writer:
                    csv_writer.writerow(asdict(pkt))
                print(
                    f"T+{pkt.mission_ms/1000:6.2f}s | #{pkt.seq:04d} | {pkt.state_name:<14s} | "
                    f"Alt {pkt.alt_m/1000:6.2f} km | Vz {pkt.vel_z_mps:7.1f} m/s | "
                    f"M{pkt.mach:4.2f} | {pkt.vbat_mv/1000:.2f}V | CRC 0x{pkt.rx_crc:04X}"
                )
    except KeyboardInterrupt:
        print(
            f"\n[BNEAT GND] Stopped. RX OK={parser.rx_ok}, CRC Err={parser.crc_errors}, "
            f"Dropped={parser.dropped_packets}"
        )
    finally:
        sock.close()
        if tlm_fh:
            tlm_fh.close()
        if csv_fh:
            csv_fh.close()


def main() -> None:
    ap = argparse.ArgumentParser(description="Project BNEAT Ground Station BNEAT-TLM v1 Decoder")
    ap.add_argument("--udp-host", default="127.0.0.1", help="UDP listen host")
    ap.add_argument("--udp-port", type=int, default=5005, help="UDP listen port")
    ap.add_argument("--file", type=Path, help="Decode a binary .tlm log file instead of UDP")
    ap.add_argument("--save-tlm", type=Path, help="Record incoming valid frames to a .tlm file")
    ap.add_argument("--save-csv", type=Path, help="Record decoded frames to a CSV file")
    args = ap.parse_args()

    if args.file:
        pkts = decode_tlm_file(args.file)
        print(f"Decoded {len(pkts)} valid BNEAT-TLM v1 frames from {args.file}")
        if pkts:
            peak = max(pkts, key=lambda p: p.alt_m)
            print(
                f"Peak Apogee: {peak.alt_m/1000:.2f} km at T+{peak.mission_ms/1000:.2f}s "
                f"(Max Mach {max(p.mach for p in pkts):.2f})"
            )
        if args.save_csv:
            with args.save_csv.open("w", newline="", encoding="utf-8") as fh:
                w = csv.DictWriter(fh, fieldnames=list(DecodedPacket.__dataclass_fields__.keys()))
                w.writeheader()
                for p in pkts:
                    w.writerow(asdict(p))
            print(f"Wrote CSV to {args.save_csv}")
    else:
        listen_udp(args.udp_host, args.udp_port, args.save_tlm, args.save_csv)


if __name__ == "__main__":
    main()
