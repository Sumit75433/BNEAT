"""Project BNEAT Phase 8 — RBAC, Two-Person Integrity (TPI) & Encrypted CCSDS Telecommand Uplink."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import os
import struct
import time
from types import MappingProxyType
from typing import Dict, List, Mapping, Set, Tuple

from comms.ccsds_secure_link import CcsdsPacket, encrypt_ccsds_payload


class OperatorRole(str, Enum):
    FLIGHT_DIRECTOR = "FLIGHT_DIRECTOR"
    RANGE_SAFETY_OFFICER = "RANGE_SAFETY_OFFICER"
    AVIONICS_LEAD = "AVIONICS_LEAD"


class CommandCode(int, Enum):
    PING = 0x01
    HOLD_COUNTDOWN = 0x02
    INHIBIT_STAGE2 = 0x10
    ARM_PYRO = 0x20
    LAUNCH_ENABLE = 0x21
    FTS_TERMINATE = 0xFF


# Required roles per command (2 roles = Two-Person Integrity required)
COMMAND_POLICY: Dict[CommandCode, Set[OperatorRole]] = {
    CommandCode.PING: {OperatorRole.AVIONICS_LEAD},
    CommandCode.HOLD_COUNTDOWN: {OperatorRole.FLIGHT_DIRECTOR},
    CommandCode.INHIBIT_STAGE2: {OperatorRole.FLIGHT_DIRECTOR},
    CommandCode.ARM_PYRO: {OperatorRole.FLIGHT_DIRECTOR, OperatorRole.AVIONICS_LEAD},
    CommandCode.LAUNCH_ENABLE: {OperatorRole.FLIGHT_DIRECTOR, OperatorRole.RANGE_SAFETY_OFFICER},
    CommandCode.FTS_TERMINATE: {OperatorRole.RANGE_SAFETY_OFFICER},  # Independent RSO authority
}


@dataclass(frozen=True)
class CommandRequest:
    """Detached, immutable view of an authority-owned telecommand request."""
    tc_seq: int
    cmd: CommandCode
    param: int
    created_ts: float
    approvals: Mapping[OperatorRole, str] = field(default_factory=lambda: MappingProxyType({}))
    transmitted: bool = False


@dataclass
class _PendingCommand:
    tc_seq: int
    cmd: CommandCode
    param: int
    created_ts: float
    approvals: Dict[OperatorRole, str] = field(default_factory=dict)
    transmitted: bool = False

    def snapshot(self) -> CommandRequest:
        return CommandRequest(
            tc_seq=self.tc_seq,
            cmd=self.cmd,
            param=self.param,
            created_ts=self.created_ts,
            approvals=MappingProxyType(dict(self.approvals)),
            transmitted=self.transmitted,
        )


class CommandAuthority:
    """Mission-critical telecommand gatekeeper with TPI, expiry, anti-replay, and CCSDS AEAD."""

    TC_APID = 0x201
    MAX_TC_SEQ = 0xFFFF
    SESSION_PREFIX_SIZE = 6  # 6-byte random session salt + 2-byte tc_seq = 8-byte unique nonce

    def __init__(
        self,
        flight_key: bytes,
        ttl_s: float = 30.0,
        start_seq: int = 1,
        session_prefix: bytes | None = None,
    ) -> None:
        if not (1 <= start_seq <= self.MAX_TC_SEQ):
            raise ValueError(f"start_seq must be in 1..{self.MAX_TC_SEQ}, got {start_seq}")
        if session_prefix is None:
            session_prefix = os.urandom(self.SESSION_PREFIX_SIZE)
        elif len(session_prefix) != self.SESSION_PREFIX_SIZE:
            raise ValueError(f"session_prefix must be {self.SESSION_PREFIX_SIZE} bytes")

        self._key = flight_key
        self._ttl_s = ttl_s
        self._session_prefix = session_prefix
        self._next_seq = start_seq
        self._last_tx_seq = start_seq - 1
        self._pending: Dict[int, _PendingCommand] = {}
        self.audit_log: List[str] = []

    def request_command(self, cmd: CommandCode, param: int = 0, now_ts: float | None = None) -> CommandRequest:
        if self._next_seq > self.MAX_TC_SEQ:
            raise OverflowError("Telecommand sequence space exhausted; rotate session/key before issuing more commands")
        if not (0 <= param <= 0xFFFFFFFF):
            raise ValueError(f"param out of uint32 range: {param}")

        ts = time.time() if now_ts is None else now_ts
        pending = _PendingCommand(tc_seq=self._next_seq, cmd=cmd, param=param, created_ts=ts)
        self._pending[pending.tc_seq] = pending
        self._next_seq += 1
        self.audit_log.append(f"REQ seq={pending.tc_seq} cmd={cmd.name} param={param}")
        return pending.snapshot()

    def get_request(self, tc_seq: int) -> CommandRequest:
        if tc_seq not in self._pending:
            raise KeyError(f"Unknown tc_seq: {tc_seq}")
        return self._pending[tc_seq].snapshot()

    def approve(self, tc_seq: int, role: OperatorRole, operator_id: str, now_ts: float | None = None) -> None:
        ts = time.time() if now_ts is None else now_ts
        if tc_seq not in self._pending:
            raise KeyError(f"Unknown tc_seq: {tc_seq}")
        req = self._pending[tc_seq]
        if req.transmitted:
            raise PermissionError(f"Command seq={tc_seq} already transmitted")
        if (ts - req.created_ts) > self._ttl_s:
            raise PermissionError(f"Command seq={tc_seq} expired")
        if role not in COMMAND_POLICY[req.cmd]:
            raise PermissionError(f"Role {role.value} not authorized for {req.cmd.name}")
        if operator_id in req.approvals.values():
            raise PermissionError("Two-Person Integrity violation: same operator cannot approve twice")
        req.approvals[role] = operator_id
        self.audit_log.append(f"APPROVE seq={tc_seq} role={role.value} op={operator_id}")

    def build_uplink_frame(self, tc_seq: int, now_ts: float | None = None) -> Tuple[bytes, bytes]:
        """Verify all required approvals and emit an encrypted CCSDS Telecommand frame + AAD."""
        ts = time.time() if now_ts is None else now_ts
        if tc_seq not in self._pending:
            raise KeyError(f"Unknown tc_seq: {tc_seq}")
        req = self._pending[tc_seq]
        if req.transmitted or tc_seq <= self._last_tx_seq:
            raise PermissionError(f"Replay blocked for seq={tc_seq}")
        if (ts - req.created_ts) > self._ttl_s:
            raise PermissionError(f"Command seq={tc_seq} expired")

        required = COMMAND_POLICY[req.cmd]
        missing = required - set(req.approvals.keys())
        if missing:
            names = ", ".join(sorted(r.value for r in missing))
            raise PermissionError(f"Missing required approval(s) for {req.cmd.name}: {names}")

        plaintext = struct.pack(">HBI", req.tc_seq, int(req.cmd), req.param)
        nonce = self._session_prefix + struct.pack(">H", req.tc_seq)
        aad = f"TC:APID={self.TC_APID}:SID={self._session_prefix.hex()}:SEQ={req.tc_seq}".encode("ascii")
        enc_payload = encrypt_ccsds_payload(self._key, nonce, plaintext, aad=aad)
        wire = CcsdsPacket(apid=self.TC_APID, seq_count=req.tc_seq & 0x3FFF, payload=enc_payload, pkt_type=1).pack()

        req.transmitted = True
        self._last_tx_seq = req.tc_seq
        self.audit_log.append(f"TX seq={req.tc_seq} cmd={req.cmd.name} bytes={len(wire)}")
        return wire, aad
