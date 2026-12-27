"""Project BNEAT Phase 7 — CCSDS 133.0-B-2 Space Packet, AEAD Encryption & Dual-Link Failover."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import hmac
import struct
from typing import Tuple

CCSDS_HDR_FMT = ">HHH"  # Big-endian 6-byte CCSDS Primary Header
CCSDS_HDR_SIZE = 6
MAX_PAYLOAD_SIZE = 65536
NONCE_SIZE = 8
TAG_SIZE = 16


@dataclass(frozen=True)
class CcsdsPacket:
    apid: int
    seq_count: int
    payload: bytes
    pkt_type: int = 0   # 0 = Telemetry (TM), 1 = Telecommand (TC)
    sec_hdr: int = 1

    def pack(self) -> bytes:
        if not (0 <= self.apid <= 0x7FF):
            raise ValueError(f"APID out of 11-bit range: {self.apid}")
        if not self.payload:
            raise ValueError("CCSDS payload must be non-empty")
        if len(self.payload) > MAX_PAYLOAD_SIZE:
            raise ValueError(f"CCSDS payload exceeds {MAX_PAYLOAD_SIZE} bytes: {len(self.payload)}")
        w0 = ((0 & 0x7) << 13) | ((self.pkt_type & 0x1) << 12) | ((self.sec_hdr & 0x1) << 11) | (self.apid & 0x7FF)
        w1 = (0x3 << 14) | (self.seq_count & 0x3FFF)  # 0x3 = standalone unsegmented packet
        w2 = len(self.payload) - 1
        return struct.pack(CCSDS_HDR_FMT, w0, w1, w2) + self.payload

    @classmethod
    def unpack(cls, raw: bytes) -> "CcsdsPacket":
        if len(raw) < CCSDS_HDR_SIZE + 1:
            raise ValueError("Truncated CCSDS packet")
        w0, w1, w2 = struct.unpack(CCSDS_HDR_FMT, raw[:CCSDS_HDR_SIZE])
        version = (w0 >> 13) & 0x7
        if version != 0:
            raise ValueError(f"Unsupported CCSDS version: {version}")
        expected_len = w2 + 1
        payload = raw[CCSDS_HDR_SIZE:]
        if len(payload) != expected_len:
            raise ValueError(f"CCSDS length mismatch: header={expected_len}, actual={len(payload)}")
        return cls(
            apid=w0 & 0x7FF,
            seq_count=w1 & 0x3FFF,
            payload=payload,
            pkt_type=(w0 >> 12) & 0x1,
            sec_hdr=(w0 >> 11) & 0x1,
        )


def _keystream(key: bytes, nonce: bytes, length: int) -> bytes:
    out = bytearray()
    ctr = 0
    while len(out) < length:
        out.extend(hashlib.sha256(key + nonce + struct.pack(">I", ctr)).digest())
        ctr += 1
    return bytes(out[:length])


def encrypt_ccsds_payload(key: bytes, nonce: bytes, plaintext: bytes, aad: bytes = b"") -> bytes:
    """Encrypt-then-MAC (SHA-256 CTR + 16-byte HMAC-SHA256) for flight telemetry/telecommand."""
    if len(nonce) != NONCE_SIZE:
        raise ValueError(f"Nonce must be {NONCE_SIZE} bytes")
    ks = _keystream(key, nonce, len(plaintext))
    ct = bytes(a ^ b for a, b in zip(plaintext, ks))
    tag = hmac.new(key, aad + nonce + ct, hashlib.sha256).digest()[:TAG_SIZE]
    return nonce + ct + tag


def decrypt_ccsds_payload(key: bytes, blob: bytes, aad: bytes = b"") -> bytes:
    if len(blob) < NONCE_SIZE + TAG_SIZE:
        raise ValueError("Truncated encrypted payload")
    nonce = blob[:NONCE_SIZE]
    ct = blob[NONCE_SIZE:-TAG_SIZE]
    rx_tag = blob[-TAG_SIZE:]
    calc_tag = hmac.new(key, aad + nonce + ct, hashlib.sha256).digest()[:TAG_SIZE]
    if not hmac.compare_digest(rx_tag, calc_tag):
        raise ValueError("Authentication tag mismatch (tampered or wrong key)")
    ks = _keystream(key, nonce, len(ct))
    return bytes(a ^ b for a, b in zip(ct, ks))


class RedundantLinkManager:
    """Automatic failover between Primary 866 MHz LoRa and Secondary S-Band/Iridium."""

    def __init__(self, min_margin_db: float = 15.0, max_consecutive_loss: int = 3) -> None:
        self.min_margin_db = min_margin_db
        self.max_consecutive_loss = max_consecutive_loss
        self.active_link = "PRIMARY_LORA_866"
        self.primary_loss_streak = 0

    def select_link(self, primary_margin_db: float, primary_ack: bool) -> Tuple[str, bool]:
        if primary_ack and primary_margin_db >= self.min_margin_db:
            self.primary_loss_streak = 0
            self.active_link = "PRIMARY_LORA_866"
            return self.active_link, False

        self.primary_loss_streak += 1
        if self.primary_loss_streak >= self.max_consecutive_loss or primary_margin_db < self.min_margin_db:
            self.active_link = "SECONDARY_SBAND_IRIDIUM"
            return self.active_link, True
        return self.active_link, False
