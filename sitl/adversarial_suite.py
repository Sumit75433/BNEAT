"""Project BNEAT Phase 4 — Adversarial Failure-Mode SITL Suite.

Red-teams the REAL fsw.flight_computer.FlightComputer against mutated trajectories,
sensor/bus failures, and RF corruption without duplicating run_sitl.py.

Usage:
    python3 -m sitl.adversarial_suite
    python3 -m sitl.adversarial_suite --export-tlm sitl/artifacts
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Callable, List, Optional

from comms.telemetry import TelemetryPacket
from fsw.flight_computer import FlightComputer, FlightState
from gnd.decoder import SyncStreamParser
from sim.trajectory_sim import MissionConfig, default_bneat_config, run_simulation
from sitl.fault_injector import FaultInjector, FaultSpec, FaultType

LAUNCH_LAT = 26.9124
LAUNCH_LON = 70.9120
M_PER_DEG_LON = 111320.0 * math.cos(math.radians(LAUNCH_LAT))


@dataclass
class AdversarialResult:
    name: str
    truth_apogee_m: float
    truth_apogee_t: float
    drogue_t: Optional[float]
    main_t: Optional[float]
    final_state: str
    transitions: List[tuple[float, str, str, float]]
    rx_ok: int
    crc_errors: int
    dropped: int


def run_adversarial_case(
    name: str,
    faults: List[FaultSpec],
    cfg_mutator: Optional[Callable[[MissionConfig], None]] = None,
    export_dir: Optional[Path] = None,
) -> AdversarialResult:
    cfg = default_bneat_config()
    if cfg_mutator is not None:
        cfg_mutator(cfg)

    sim = run_simulation(cfg)
    injector = FaultInjector(faults, seed=42)
    fc = FlightComputer(
        ground_alt_m=cfg.launch_alt_m,
        main_deploy_agl_m=cfg.main_deploy_agl_m,
        two_stage=(cfg.stage2 is not None),
    )
    decoder = SyncStreamParser()

    prev_state = fc.state
    transitions: List[tuple[float, str, str, float]] = []
    drogue_t: Optional[float] = None
    main_t: Optional[float] = None
    seq = 0
    raw_tlm = bytearray()

    for idx, s in enumerate(sim.steps):
        sample = injector.make_sensor_sample(s)
        tlm = fc.step(sample)

        if tlm.state != prev_state:
            transitions.append((s.t, prev_state.name, tlm.state.name, s.z / 1000.0))
            if tlm.state == FlightState.APOGEE and drogue_t is None:
                drogue_t = s.t
            if tlm.state == FlightState.MAIN_DESCENT and main_t is None:
                main_t = s.t
            prev_state = tlm.state

        if idx % 10 == 0:
            # Flags aligned with gnd/mission_control.html:
            # bit0=BARO_GATED, bit1=S2_IGN, bit2=DROGUE, bit3=MAIN
            s2_active = int(int(tlm.state) >= 4)
            flags = (
                (int(tlm.baro_gated) << 0)
                | (s2_active << 1)
                | (int(tlm.drogue_fired) << 2)
                | (int(tlm.main_fired) << 3)
            )
            pkt = TelemetryPacket(
                seq=seq,
                mission_ms=int(s.t * 1000),
                state=int(tlm.state),
                flags=flags,
                alt_m=tlm.alt_m,
                vel_z_mps=tlm.vel_z_mps,
                accel_z_g=tlm.accel_z_g,
                mach=tlm.mach,
                lat_deg=LAUNCH_LAT,
                lon_deg=LAUNCH_LON + s.x / M_PER_DEG_LON,
                vbat_mv=8150,
            )
            rx = injector.corrupt_rf_frame(pkt.pack(), s.t)
            if rx is not None:
                raw_tlm.extend(rx)
                decoder.feed(rx)
            seq += 1

    if export_dir is not None:
        export_dir.mkdir(parents=True, exist_ok=True)
        slug = name.lower().replace(" ", "_").replace("/", "_").replace("+", "plus")
        (export_dir / f"{slug}.tlm").write_bytes(bytes(raw_tlm))

    return AdversarialResult(
        name=name,
        truth_apogee_m=sim.apogee_m,
        truth_apogee_t=sim.apogee_t,
        drogue_t=drogue_t,
        main_t=main_t,
        final_state=fc.state.name,
        transitions=transitions,
        rx_ok=decoder.rx_ok,
        crc_errors=decoder.crc_errors,
        dropped=decoder.dropped_packets,
    )


def _mut_tilt_15deg(cfg: MissionConfig) -> None:
    cfg.launch_angle_deg = 75.0  # 15 deg off vertical


def _mut_s2_ignition_failure(cfg: MissionConfig) -> None:
    # Stage 2 remains attached as dead mass; FlightComputer still expects two_stage=True
    assert cfg.stage2 is not None
    cfg.stage2.dry_mass_kg += cfg.stage2.prop_mass_kg
    cfg.stage2.prop_mass_kg = 0.0
    cfg.stage2.avg_thrust_n = 0.0


def build_adversarial_suite():
    def req(cond: bool, msg: str) -> None:
        if not cond:
            raise AssertionError(msg)

    return [
        (
            "Severe Transonic Shock (+8.5 kPa) + 20km Baro Ceiling",
            [
                FaultSpec(FaultType.TRANSONIC_BARO_SPIKE, magnitude=8500.0),
                FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=5500.0),
            ],
            None,
            lambda r: (
                req(r.drogue_t is not None, "Drogue never fired"),
                req(abs(r.drogue_t - r.truth_apogee_t) < 3.0, f"Drogue err {r.drogue_t - r.truth_apogee_t:+.2f}s"),
                req(r.main_t is not None, "Main chute never fired"),
            ),
        ),
        (
            "Barometer SPI Bus Freeze at T+4s",
            [FaultSpec(FaultType.BARO_BUS_FREEZE, t_start=4.0, t_end=9999.0)],
            None,
            lambda r: (
                req(r.drogue_t is not None and abs(r.drogue_t - r.truth_apogee_t) < 4.0,
                    f"Frozen baro broke apogee detect (drogue={r.drogue_t}, truth={r.truth_apogee_t:.2f}s)"),
                req(r.main_t is not None, "Frozen baro prevented main deployment"),
            ),
        ),
        (
            "15 deg Off-Nominal Launch Tilt",
            [
                FaultSpec(FaultType.TRANSONIC_BARO_SPIKE, magnitude=2500.0),
                FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=2500.0),
            ],
            _mut_tilt_15deg,
            lambda r: (
                req(r.drogue_t is not None and abs(r.drogue_t - r.truth_apogee_t) < 3.5,
                    f"Off-nominal tilt broke apogee (drogue={r.drogue_t}, truth={r.truth_apogee_t:.2f}s)"),
                req(r.main_t is not None, "Main chute never fired at 15 deg tilt"),
            ),
        ),
        (
            "Stage-2 Motor Ignition Failure (Dead Sustainer)",
            [FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=2500.0)],
            _mut_s2_ignition_failure,
            lambda r: (
                req(r.drogue_t is not None, f"FSM hung in {r.final_state} after S2 failure — ballistic impact!"),
                req(r.main_t is not None, "Main chute never fired after S2 failure"),
            ),
        ),
        (
            "ICM-42688-P ±16g Accel Saturation Audit",
            [
                FaultSpec(FaultType.IMU_16G_CLIP, magnitude=16.0),
                FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=2500.0),
            ],
            None,
            lambda r: (
                req(r.drogue_t is not None and abs(r.drogue_t - r.truth_apogee_t) < 3.0,
                    f"±16g clip caused apogee error {r.drogue_t - r.truth_apogee_t:+.2f}s "
                    "(need ADXL375 high-G aux accel handoff!)"),
                req(r.main_t is not None, "Main chute failed after ±16g clip"),
            ),
        ),
        (
            "IMU Bias Step (+0.35g) + Random Baro Glitches",
            [
                FaultSpec(FaultType.IMU_BIAS_STEP, t_start=12.0, t_end=9999.0, magnitude=3.43),
                FaultSpec(FaultType.BARO_SINGLE_GLITCH, t_start=2.0, t_end=400.0, magnitude=6000.0, probability=0.02),
                FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=2500.0),
            ],
            None,
            lambda r: (
                req(r.drogue_t is not None and r.drogue_t > 20.0, f"Premature drogue at {r.drogue_t}s"),
                req(r.main_t is not None, "Main chute never fired"),
            ),
        ),
        (
            "15% LoRa Packet Loss + 10% Wire CRC Corruption",
            [
                FaultSpec(FaultType.BARO_STRAT_CEILING, magnitude=2500.0),
                FaultSpec(FaultType.RF_PACKET_DROP, probability=0.15),
                FaultSpec(FaultType.RF_CRC_CORRUPTION, probability=0.10),
            ],
            None,
            lambda r: (
                req(r.crc_errors > 0, "Injected CRC faults were not detected by SyncStreamParser"),
                req(r.dropped > 0, "Injected packet drops were not tracked"),
                req(r.rx_ok > 100, f"Too few packets recovered: {r.rx_ok}"),
                req(r.drogue_t is not None and r.main_t is not None, "Recovery failed under RF loss"),
            ),
        ),
    ]


def main() -> None:
    ap = argparse.ArgumentParser(description="Project BNEAT Phase 4 Adversarial SITL Suite")
    ap.add_argument("--export-tlm", type=Path, default=None, help="Export .tlm logs for gnd/mission_control.html")
    args = ap.parse_args()

    suite = build_adversarial_suite()
    passed = 0
    print("=== PROJECT BNEAT PHASE 4 — REAL-FSW ADVERSARIAL SITL ===")
    for name, faults, mutator, verify in suite:
        res = run_adversarial_case(name, faults, cfg_mutator=mutator, export_dir=args.export_dir)
        try:
            verify(res)
            passed += 1
            tag = "PASS"
        except AssertionError as exc:
            tag = f"FAIL: {exc}"

        d_err = f"{res.drogue_t - res.truth_apogee_t:+.2f}s" if res.drogue_t is not None else "NONE"
        print(
            f"[{tag}]\n"
            f"    Case: {name}\n"
            f"    Apogee={res.truth_apogee_m/1000:.2f}km @{res.truth_apogee_t:.1f}s | "
            f"DrogueErr={d_err} | MainT={res.main_t} | Final={res.final_state} | "
            f"RX={res.rx_ok} CRC_Rej={res.crc_errors} Drop={res.dropped}"
        )

    print(f"\nResult: {passed}/{len(suite)} adversarial scenarios passed.")
    if passed != len(suite):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
