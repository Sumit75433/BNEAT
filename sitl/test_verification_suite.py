"""Project BNEAT — Verification Suite for Bugs 10, 11, 12, 14, 15, 16."""
from __future__ import annotations

import math
from pathlib import Path
import subprocess
import numpy as np
import pytest

from comms.telemetry import PACKET_SIZE, TelemetryPacket
from gnd.decoder import SyncStreamParser
from sim.monte_carlo import run_monte_carlo
from sim.six_dof import SixDOFConfig, euler_to_quat_launch, quat_mul, quat_to_dcm, run_six_dof

REPO_ROOT = Path(__file__).resolve().parents[1]

CPP_VERIFY_SRC = r"""
#include "fsw/firmware/attitude_estimator.hpp"
#include "fsw/firmware/icm42688p.hpp"
#include "fsw/firmware/ms5611_baro.hpp"
#include "fsw/firmware/pyro_controller.hpp"
#include "fsw/firmware/telemetry_codec.hpp"
#include "fsw/firmware/ubx_max_m10s.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace bneat;

static hal::BusStatus g_spi_status = hal::BusStatus::OK;
static uint8_t g_whoami = 0x47;
static int16_t g_accel_raw = 2048;

static hal::BusStatus mock_spi(uint8_t, hal::GpioPin, std::span<const uint8_t> tx, std::span<uint8_t> rx) {
    if (g_spi_status != hal::BusStatus::OK) return g_spi_status;
    if (tx.size() == 2 && tx[0] == (0x75 | 0x80)) { rx[1] = g_whoami; return hal::BusStatus::OK; }
    if (tx.size() == 15 && tx[0] == (0x1D | 0x80)) {
        rx[7] = static_cast<uint8_t>((g_accel_raw >> 8) & 0xFF);
        rx[8] = static_cast<uint8_t>(g_accel_raw & 0xFF);
        return hal::BusStatus::OK;
    }
    return hal::BusStatus::OK;
}

int main() {
    // 1. Bug 14: Emit exact 36-byte BNEAT-TLM v1 vector for Python byte-for-byte check
    comms::TelemetryFields tf{};
    tf.seq = 42; tf.mission_ms = 12345; tf.state = 5; tf.flags = 0x13;
    tf.alt_m = 31250.5f; tf.vel_z_mps = 412.25f; tf.accel_z_g = -0.95f;
    tf.mach = 1.42f; tf.lat_e7 = 269124000; tf.lon_e7 = 709120000; tf.vbat_mv = 7810;
    auto wire = comms::pack_telemetry(tf);
    for (uint8_t b : wire) std::printf("%02X", b);
    std::printf("\n");

    // 2. Bug 15: Sensor & Pyro fault propagation
    hal::PlatformHAL::sitl_spi_hook_ = mock_spi;
    drivers::Icm42688P<> imu(0, {0, 1});
    g_whoami = 0x00; assert(!imu.init());
    g_whoami = 0x47; assert(imu.init());

    // Stuck SPI register after 8 identical reads
    drivers::ImuSample s{};
    for (int i = 0; i < 9; ++i) s = imu.read();
    assert((s.faults & drivers::FAULT_STUCK_DATA) != 0);

    // ±16g rail saturation detection
    g_accel_raw = 32760;
    s = imu.read();
    assert((s.faults & drivers::FAULT_ACCEL_SATURATED) != 0);

    // SPI timeout fault
    g_spi_status = hal::BusStatus::TIMEOUT;
    s = imu.read();
    assert((s.faults & drivers::FAULT_BUS_TIMEOUT) != 0);
    g_spi_status = hal::BusStatus::OK;

    // MS5611 PROM CRC-4 rejection on corrupt PROM
    std::array<uint16_t, 8> bad_prom{1, 2, 3, 4, 5, 6, 7, 0x000F};
    assert(!drivers::BaroMS5611<>::verify_crc4(bad_prom));

    // UBX-NAV-PVT rejects corrupted checksum
    drivers::UbxMaxM10S gnss;
    uint8_t bad_ubx[100] = {0xB5, 0x62, 0x01, 0x07, 92, 0};
    bool parsed = false;
    for (uint8_t b : bad_ubx) parsed |= gnss.feed(b);
    assert(!parsed);

    // PyroBank: tilt lockout >= 20 deg + primary-to-backup open-circuit failover
    std::array<drivers::PyroChannelCfg, 6> pcfg{{
        {{1,0},0,450,1500000}, {{1,1},1,450,1500000},
        {{1,2},2,450,1500000}, {{1,3},3,450,1500000},
        {{1,4},4,450,1500000}, {{1,5},5,450,1500000},
    }};
    for (int i = 0; i < 6; ++i) hal::PlatformHAL::sitl_adc_mv_[i] = 1200;
    drivers::PyroBank<> pyro(pcfg);
    assert(pyro.arm_all(drivers::PyroBank<>::ARM_MAGIC, true));
    assert(pyro.fire_event(drivers::PyroEvent::S2_IGNITION, drivers::PyroBank<>::ARM_MAGIC, 22.0f) == -1);
    hal::PlatformHAL::sitl_adc_mv_[2] = 0; // Drogue primary open circuit
    bool used_bak = false;
    assert(pyro.fire_event(drivers::PyroEvent::DROGUE, drivers::PyroBank<>::ARM_MAGIC, 0.0f, &used_bak) == 3);
    assert(used_bak);

    // 3. Bug 16: C++ AttitudeEstimator quaternion norm, tilt, and body->Earth frame rotation
    firmware::AttitudeEstimator att;
    float gyro_pitch[3] = {0.0f, 30.0f, 0.0f}; // 30 deg/s pitch for 1.0 s -> 30 deg tilt
    float accel_1g[3]   = {0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 100; ++i) att.update(gyro_pitch, accel_1g, 0.01, false);
    assert(std::abs(att.tilt_deg() - 30.0) < 0.2);
    double qnorm = std::sqrt(att.q[0]*att.q[0]+att.q[1]*att.q[1]+att.q[2]*att.q[2]+att.q[3]*att.q[3]);
    assert(std::abs(qnorm - 1.0) < 1e-9);
    // 10 g pure axial thrust at 30 deg tilt -> Earth Z accel = (10*cos(30) - 1) * g0
    float accel_boost[3] = {0.0f, 0.0f, 10.0f};
    double expected_az = (10.0 * std::cos(30.0 * firmware::AttitudeEstimator::DEG2RAD) - 1.0) * 9.80665;
    assert(std::abs(att.earth_vertical_accel_mps2(accel_boost) - expected_az) < 0.15);
    return 0;
}
"""


def test_cpp_telemetry_sensors_and_attitude(tmp_path: Path) -> None:
    """Bugs 14, 15, 16: C++ telemetry parity, driver fault propagation, and attitude math."""
    src = tmp_path / "verify_cpp.cpp"
    exe = tmp_path / "verify_cpp"
    src.write_text(CPP_VERIFY_SRC, encoding="utf-8")

    comp = subprocess.run(
        ["g++", "-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{REPO_ROOT}", str(src), "-o", str(exe)],
        capture_output=True, text=True,
    )
    assert comp.returncode == 0, f"Compile failed:\n{comp.stderr}"
    run = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    cpp_hex = run.stdout.strip()

    py_pkt = TelemetryPacket(
        seq=42, mission_ms=12345, state=5, flags=0x13,
        alt_m=31250.5, vel_z_mps=412.25, accel_z_g=-0.95,
        mach=1.42, lat_deg=26.9124, lon_deg=70.9120, vbat_mv=7810,
    )
    assert cpp_hex == py_pkt.pack().hex().upper(), "Python <-> C++ BNEAT-TLM v1 byte mismatch!"


def test_malformed_and_truncated_telemetry_packets() -> None:
    """Bug 14: Reject truncated, bad-sync, and CRC-corrupted frames; resync cleanly."""
    good = TelemetryPacket(1, 1000, 2, 0x01, 500.0, 120.0, 8.5, 0.35, 26.91, 70.91, 7800).pack()
    bad_crc = bytearray(good); bad_crc[12] ^= 0xFF
    bad_sync = b"\x00\x00" + good[2:]
    truncated = good[:20]

    with pytest.raises(ValueError):
        TelemetryPacket.unpack(bytes(bad_crc))
    with pytest.raises(ValueError):
        TelemetryPacket.unpack(bad_sync)
    with pytest.raises(ValueError):
        TelemetryPacket.unpack(truncated)

    parser = SyncStreamParser()
    recovered = parser.feed(b"\xDE\xAD\xBE\xEF" + bytes(bad_crc) + truncated + good)
    assert len(recovered) == 1 and recovered[0].seq == 1
    assert parser.crc_errors >= 1


def test_six_dof_quaternions_and_flutter_margin() -> None:
    """Bugs 12 & 16: Quaternion orthogonality/alignment and >=1.25x fin flutter margin."""
    q = euler_to_quat_launch(elev_deg=87.0, azim_deg=90.0)
    assert abs(np.linalg.norm(q) - 1.0) < 1e-12
    dcm = quat_to_dcm(q)
    assert np.allclose(dcm.T @ dcm, np.eye(3), atol=1e-12)
    assert abs(np.linalg.det(dcm) - 1.0) < 1e-12
    # Body +Z should tilt 3 deg from vertical toward +East
    tilt_deg = math.degrees(math.acos(float(dcm[2, 2])))
    assert abs(tilt_deg - 3.0) < 1e-6

    q_inv = np.array([q[0], -q[1], -q[2], -q[3]])
    assert np.allclose(quat_mul(q, q_inv), np.array([1.0, 0.0, 0.0, 0.0]), atol=1e-12)

    res = run_six_dof(SixDOFConfig())
    assert res.min_flutter_margin >= 1.25, f"Flutter margin {res.min_flutter_margin:.2f}x < 1.25x"


def test_monte_carlo_validation_and_separate_pass_rates(tmp_path: Path) -> None:
    """Bugs 10 & 11: Reject n_runs <= 0 and report independent + joint pass rates."""
    with pytest.raises(ValueError):
        run_monte_carlo(n_runs=0)
    with pytest.raises(ValueError):
        run_monte_carlo(n_runs=-5)

    summary = run_monte_carlo(n_runs=5, plot_path=str(tmp_path / "mc.png"))
    for key in ("pct_over_30km", "pct_in_50km", "pct_flutter_ok", "pct_tilt_ok", "pct_all_criteria_passed"):
        assert key in summary
    assert summary["min_flutter_margin"] >= 1.25
