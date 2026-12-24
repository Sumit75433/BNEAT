"""Project BNEAT: 36-byte Binary Telemetry Protocol (CRC-16-CCITT) & LoRa Link Budget."""
from dataclasses import dataclass
import math
import struct

SYNC_WORD = 0xB4EA
PACKET_FMT = "<HHIBBfffhiiHH"
PACKET_SIZE = struct.calcsize(PACKET_FMT)
assert PACKET_SIZE == 36, f"Expected 36-byte packet, got {PACKET_SIZE}"


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


@dataclass
class TelemetryPacket:
    seq: int
    mission_ms: int
    state: int
    flags: int
    alt_m: float
    vel_z_mps: float
    accel_z_g: float
    mach: float
    lat_deg: float
    lon_deg: float
    vbat_mv: int

    def pack(self) -> bytes:
        body = struct.pack(
            "<HHIBBfffhiiH",
            SYNC_WORD,
            self.seq & 0xFFFF,
            self.mission_ms & 0xFFFFFFFF,
            self.state & 0xFF,
            self.flags & 0xFF,
            self.alt_m,
            self.vel_z_mps,
            self.accel_z_g,
            int(round(self.mach * 100.0)),
            int(round(self.lat_deg * 1e7)),
            int(round(self.lon_deg * 1e7)),
            self.vbat_mv & 0xFFFF,
        )
        crc = crc16_ccitt(body)
        return body + struct.pack("<H", crc)

    @classmethod
    def unpack(cls, raw: bytes) -> "TelemetryPacket":
        if len(raw) != PACKET_SIZE:
            raise ValueError(f"Invalid packet length: {len(raw)}")
        sync, seq, ms, state, flags, alt, vel, acc, mach_x100, lat_e7, lon_e7, vbat, rx_crc = struct.unpack(PACKET_FMT, raw)
        if sync != SYNC_WORD:
            raise ValueError(f"Bad sync word: 0x{sync:04X}")
        calc_crc = crc16_ccitt(raw[:-2])
        if rx_crc != calc_crc:
            raise ValueError(f"CRC mismatch: rx=0x{rx_crc:04X} calc=0x{calc_crc:04X}")
        return cls(
            seq=seq,
            mission_ms=ms,
            state=state,
            flags=flags,
            alt_m=alt,
            vel_z_mps=vel,
            accel_z_g=acc,
            mach=mach_x100 / 100.0,
            lat_deg=lat_e7 / 1e7,
            lon_deg=lon_e7 / 1e7,
            vbat_mv=vbat,
        )


def lora_link_budget(
    slant_range_km: float = 45.0,
    freq_mhz: float = 866.0,
    tx_power_dbm: float = 22.0,
    tx_gain_dbi: float = 2.0,
    rx_gain_dbi: float = 9.0,
    cable_losses_db: float = 3.0,
    rx_sensitivity_dbm: float = -134.0,
) -> dict:
    """Compute free-space path loss and link fade margin for high-altitude LoRa."""
    fspl_db = 32.44 + 20.0 * math.log10(slant_range_km) + 20.0 * math.log10(freq_mhz)
    rx_power_dbm = tx_power_dbm + tx_gain_dbi + rx_gain_dbi - cable_losses_db - fspl_db
    fade_margin_db = rx_power_dbm - rx_sensitivity_dbm
    return {
        "slant_range_km": slant_range_km,
        "freq_mhz": freq_mhz,
        "fspl_db": round(fspl_db, 2),
        "rx_power_dbm": round(rx_power_dbm, 2),
        "fade_margin_db": round(fade_margin_db, 2),
        "link_ok": fade_margin_db >= 15.0,
    }
