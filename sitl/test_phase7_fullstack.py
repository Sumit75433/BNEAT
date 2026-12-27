"""Project BNEAT Phase 7 — Verification for Hybrid Nav, GNC, FDIR, RT Scheduler & CCSDS Secure Link."""
from __future__ import annotations

from pathlib import Path
import struct
import subprocess
import pytest

from comms.ccsds_secure_link import (
    CcsdsPacket,
    MAX_PAYLOAD_SIZE,
    RedundantLinkManager,
    decrypt_ccsds_payload,
    encrypt_ccsds_payload,
)

REPO_ROOT = Path(__file__).resolve().parents[1]

CPP_PHASE7_TEST = r"""
#include "fsw/fdir/fdir_manager.hpp"
#include "fsw/firmware/rt_scheduler.hpp"
#include "fsw/gnc/guidance_control.hpp"
#include "fsw/gnc/hybrid_nav.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace bneat;

static uint32_t g_fake_us = 0;
static int g_fast_runs = 0, g_slow_runs = 0;

static void fast_task() noexcept { g_fake_us += 400; ++g_fast_runs; }
static void slow_task() noexcept { g_fake_us += 2500; ++g_slow_runs; } // Exceeds 2000 us budget

int main() {
    // 1. HybridNavFilter: predicts cleanly, rejects spoofed GNSS position & velocity jumps
    gnc::HybridNavFilter nav(430.0);
    for (int i = 0; i < 100; ++i) nav.predict({0.0, 0.0, 10.0}, 0.01);
    assert(std::abs(nav.state().pos_enu_m[2] - 435.0) < 0.2);
    assert(!nav.update_gnss({5000.0, 0.0, 435.0}, {0.0, 0.0, 10.0})); // Spoofed 5 km jump rejected
    assert(nav.state().gnss_rejected);
    assert(!nav.update_gnss({0.0, 0.0, 435.0}, {1000.0, 0.0, 10.0})); // Spoofed velocity jump rejected
    assert(nav.state().gnss_rejected);
    assert(nav.update_baro(435.2));
    assert(!nav.state().baro_rejected);

    // 2. Guidance & TVC Control: ZEM/ZEV exact hover G0 + gimbal saturation & slew limit
    auto hover = gnc::ActiveGuidance::powered_descent_zem_zev(
        {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0);
    assert(std::abs(hover.accel_cmd_enu[2] - gnc::ActiveGuidance::G0) < 1e-9);

    auto tgt = gnc::ActiveGuidance::powered_descent_zem_zev(
        {20.0, 0.0, 100.0}, {0.0, 0.0, -25.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, 6.0);
    assert(tgt.accel_cmd_enu[2] > 9.8);

    gnc::TvcPidController tvc;
    auto cmd = tvc.update(0.5, 0.0, 0.0, 0.0, 10.0, 0.01); // Large pitch error
    assert(std::abs(cmd.pitch_gimbal_rad) <= tvc.max_slew_rad_s * 0.01 + 1e-9);

    // 3. FDIR: TMR isolates outlier, handles overlapping pairs & avoids DBL_MAX overflow
    auto v = fdir::FdirManager::vote_tmr({100.0, 100.4, 250.0}, 1.0);
    assert(!v.all_failed && v.isolated_channel == 2 && std::abs(v.voted_value - 100.2) < 1e-6);

    auto v_overlap = fdir::FdirManager::vote_tmr({0.0, 0.9, -0.9}, 1.0);
    assert(!v_overlap.all_failed && std::abs(v_overlap.voted_value - 0.0) < 1e-9);

    const double dmax = std::numeric_limits<double>::max();
    auto v_max = fdir::FdirManager::vote_tmr({dmax, dmax, dmax}, 1.0);
    assert(!v_max.all_failed && std::isfinite(v_max.voted_value));

    fdir::FdirManager fdir_mgr;
    assert(fdir_mgr.evaluate(false, false, 22.0, 7800) == fdir::RecoveryAction::INHIBIT_STAGE2);
    assert(fdir_mgr.evaluate(false, false, 5.0, 6200) == fdir::RecoveryAction::ABORT_SAFE_RECOVERY);

    // 4. Deterministic RT Scheduler: tracks WCET, catches deadline miss & rejects unsafe period
    firmware::DeterministicScheduler<4> sched;
    assert(!sched.register_task(fast_task, std::numeric_limits<uint32_t>::max(), 1'000));
    assert(sched.register_task(fast_task, 10'000, 1'000));
    assert(sched.register_task(slow_task, 50'000, 2'000));
    sched.tick([]() noexcept { return g_fake_us; });
    assert(g_fast_runs == 1 && g_slow_runs == 1);
    assert(sched.stats(0).deadline_misses == 0);
    assert(sched.stats(1).deadline_misses == 1 && sched.stats(1).wcet_us == 2500);
    return 0;
}
"""


def test_cpp_phase7_gnc_fdir_and_rt_scheduler(tmp_path: Path) -> None:
    src = tmp_path / "test_p7.cpp"
    exe = tmp_path / "test_p7"
    src.write_text(CPP_PHASE7_TEST, encoding="utf-8")
    comp = subprocess.run(
        ["g++", "-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{REPO_ROOT}", str(src), "-o", str(exe)],
        capture_output=True, text=True,
    )
    assert comp.returncode == 0, f"Compile failed:\n{comp.stderr}"
    subprocess.run([str(exe)], check=True)


def test_ccsds_authenticated_encryption_and_failover() -> None:
    key = b"BNEAT_FLIGHT_KEY_2026_32BYTES!!!"
    nonce = struct.pack(">Q", 1001)
    plaintext = b"BNEAT-TLM-v1-PAYLOAD-36-BYTES-012345"

    enc = encrypt_ccsds_payload(key, nonce, plaintext, aad=b"APID=0x101")
    pkt = CcsdsPacket(apid=0x101, seq_count=42, payload=enc)
    wire = pkt.pack()
    decoded = CcsdsPacket.unpack(wire)
    assert decoded.apid == 0x101 and decoded.seq_count == 42
    assert decrypt_ccsds_payload(key, decoded.payload, aad=b"APID=0x101") == plaintext

    # Empty plaintext round-trip consistency & max payload length guard
    enc_empty = encrypt_ccsds_payload(key, nonce, b"", aad=b"EMPTY")
    assert decrypt_ccsds_payload(key, enc_empty, aad=b"EMPTY") == b""
    with pytest.raises(ValueError):
        CcsdsPacket(apid=0x101, seq_count=1, payload=b"x" * (MAX_PAYLOAD_SIZE + 1)).pack()

    # Tampered ciphertext must fail authentication
    tampered = bytearray(decoded.payload)
    tampered[10] ^= 0xFF
    with pytest.raises(ValueError):
        decrypt_ccsds_payload(key, bytes(tampered), aad=b"APID=0x101")

    # Redundant link failover
    link = RedundantLinkManager(min_margin_db=15.0, max_consecutive_loss=3)
    assert link.select_link(25.0, True) == ("PRIMARY_LORA_866", False)
    assert link.select_link(11.0, False) == ("SECONDARY_SBAND_IRIDIUM", True)
