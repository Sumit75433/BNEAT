"""Project BNEAT Phase 8 — Verification for Command Auth, Range Safety/FTS & Mission Planner."""
from __future__ import annotations

import struct
import pytest

from comms.ccsds_secure_link import CcsdsPacket, decrypt_ccsds_payload
from gnd.command_auth import CommandAuthority, CommandCode, OperatorRole
from gnd.mission_planner import PreFlightInputs, evaluate_launch_commit
from gnd.range_safety import KeepOutZone, RangeSafetySystem, RangeStatus


def test_command_auth_tpi_encryption_and_replay_protection() -> None:
    key = b"BNEAT_TC_KEY_2026_32BYTES_SECURE"
    auth = CommandAuthority(flight_key=key, ttl_s=30.0)

    req = auth.request_command(CommandCode.ARM_PYRO, param=0x01, now_ts=1000.0)
    # Missing approvals must fail
    with pytest.raises(PermissionError):
        auth.build_uplink_frame(req.tc_seq, now_ts=1001.0)

    # First approval (Flight Director) alone is insufficient for TPI
    auth.approve(req.tc_seq, OperatorRole.FLIGHT_DIRECTOR, "OP_SUMIT", now_ts=1002.0)
    with pytest.raises(PermissionError):
        auth.build_uplink_frame(req.tc_seq, now_ts=1003.0)

    # Same operator cannot approve second role
    with pytest.raises(PermissionError):
        auth.approve(req.tc_seq, OperatorRole.AVIONICS_LEAD, "OP_SUMIT", now_ts=1004.0)

    # Independent second operator completes TPI
    auth.approve(req.tc_seq, OperatorRole.AVIONICS_LEAD, "OP_AVIONICS", now_ts=1005.0)
    wire, aad = auth.build_uplink_frame(req.tc_seq, now_ts=1006.0)

    # Replay must be blocked
    with pytest.raises(PermissionError):
        auth.build_uplink_frame(req.tc_seq, now_ts=1007.0)

    # Verify CCSDS Telecommand packet decrypts to exact command
    pkt = CcsdsPacket.unpack(wire)
    assert pkt.pkt_type == 1 and pkt.apid == CommandAuthority.TC_APID
    pt = decrypt_ccsds_payload(key, pkt.payload, aad=aad)
    seq, code, param = struct.unpack(">HBI", pt)
    assert (seq, code, param) == (req.tc_seq, int(CommandCode.ARM_PYRO), 0x01)


def test_range_safety_iip_keep_in_and_keep_out() -> None:
    rso = RangeSafetySystem(
        keep_in_radius_km=50.0,
        keep_out_zones=[KeepOutZone("Township_A", east_km=12.0, north_km=0.0, radius_km=3.0)],
    )

    # Nominal vertical ascent -> GREEN
    a_ok = rso.evaluate(pos_enu_m=(500.0, 0.0, 5000.0), vel_enu_mps=(40.0, 0.0, 400.0))
    assert a_ok.status == RangeStatus.GREEN

    # Trajectory aimed straight into Township_A keep-out zone -> FTS recommended
    a_ko = rso.evaluate(pos_enu_m=(2000.0, 0.0, 5000.0), vel_enu_mps=(300.0, 0.0, 10.0))
    assert a_ko.status == RangeStatus.VIOLATION_FTS_RECOMMENDED

    # High horizontal velocity exceeding 50 km keep-in boundary -> FTS recommended
    a_out = rso.evaluate(pos_enu_m=(10_000.0, 0.0, 15_000.0), vel_enu_mps=(900.0, 0.0, 200.0))
    assert a_out.status == RangeStatus.VIOLATION_FTS_RECOMMENDED

    rso.mark_terminated()
    assert rso.evaluate((0.0, 0.0, 1000.0), (0.0, 0.0, 0.0)).status == RangeStatus.FTS_TERMINATED


def test_mission_planner_go_no_go_and_rail_compensation() -> None:
    nominal = PreFlightInputs(
        surface_wind_mps=8.0,
        jet_wind_mps=26.0,
        vbat_mv=8150,
        pyro_continuity_ok=True,
        gnss_3d_fix=True,
        lora_margin_db=28.0,
        predicted_p95_range_km=32.0,
    )
    rep_go = evaluate_launch_commit(nominal)
    assert rep_go.go_for_launch is True
    assert rep_go.recommended_rail_elev_deg > nominal.nominal_rail_elev_deg

    bad = PreFlightInputs(
        surface_wind_mps=15.0,
        jet_wind_mps=26.0,
        vbat_mv=7200,
        pyro_continuity_ok=False,
        gnss_3d_fix=True,
        lora_margin_db=28.0,
        predicted_p95_range_km=32.0,
    )
    rep_nogo = evaluate_launch_commit(bad)
    assert rep_nogo.go_for_launch is False
    assert {"surface_wind_ok", "battery_ok", "pyro_continuity_ok"} <= set(rep_nogo.no_go_reasons)
