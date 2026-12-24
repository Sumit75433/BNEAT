"""Project BNEAT Phase 4 — Closed-Loop 6-DOF Adversarial Fault-Injection SITL Suite.

Run via CLI:   python3 -m sitl.fault_injection
Run via CI:    pytest -v sitl/fault_injection.py
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
import math
import random
from typing import List, Optional, Tuple

import numpy as np

from comms.telemetry import TelemetryPacket
from fsw.flight_computer import FlightComputer, FlightState, SensorSample
from gnd.decoder import SyncStreamParser
from sim.atmosphere import G0, get_atmosphere
from sim.six_dof import (
    SixDOFConfig,
    WindModel,
    _cd_mach,
    euler_to_quat_launch,
    quat_mul,
    quat_to_dcm,
)


class FaultType(Enum):
    TRANSONIC_BARO_SPIKE = auto()
    BARO_STRAT_SAT       = auto()
    BARO_STUCK_FREEZE    = auto()
    S2_IGNITION_FAILURE  = auto()
    RF_PACKET_DROP       = auto()
    RF_CRC_CORRUPTION    = auto()


@dataclass(frozen=True)
class FaultSpec:
    fault_type: FaultType
    t_start: float = 0.0
    t_end: float = 1e9
    magnitude: float = 0.0
    probability: float = 1.0


@dataclass
class FaultRunTrace:
    name: str
    samples: List[SensorSample]
    py_states: List[int]
    py_baro_gated: List[bool]
    py_drogue: List[bool]
    py_main: List[bool]
    py_alt_m: List[float]
    truth_apogee_m: float
    truth_apogee_t: float
    drogue_t: Optional[float]
    drogue_alt_m: Optional[float]
    main_t: Optional[float]
    main_agl_m: Optional[float]
    s2_phys_ignited: bool
    s2_inhibited_tilt: bool
    landing_vz_mps: float
    final_state: FlightState
    rx_ok: int
    crc_errors: int
    dropped_packets: int


def run_closed_loop_6dof_fault(
    name: str,
    faults: List[FaultSpec],
    cfg: Optional[SixDOFConfig] = None,
    seed: int = 2026,
) -> FaultRunTrace:
    """Closed-loop 100 Hz 6-DOF quaternion flight driven by FlightComputer pyro outputs."""
    cfg = cfg or SixDOFConfig()
    rng = random.Random(seed)
    fc = FlightComputer(ground_alt_m=cfg.launch_alt_m, main_deploy_agl_m=cfg.main_deploy_agl_m, two_stage=True)
    assert fc.state == FlightState.PAD_IDLE
    assert fc.arm(continuity_ok=True)
    assert fc.state == FlightState.ARMED

    decoder = SyncStreamParser()
    force_s2_fail = any(f.fault_type == FaultType.S2_IGNITION_FAILURE for f in faults)

    r = np.array([0.0, 0.0, cfg.launch_alt_m], dtype=float)
    v = np.zeros(3, dtype=float)
    q = euler_to_quat_launch(cfg.launch_elev_deg, cfg.launch_azim_deg)
    omega = np.zeros(3, dtype=float)

    t = 0.0
    dt = 0.01  # Exact 100 Hz FSW loop
    s2_burn_t0: Optional[float] = None
    drogue_deployed = False
    main_deployed = False
    drogue_t: Optional[float] = None
    drogue_alt_m: Optional[float] = None
    main_t: Optional[float] = None
    main_agl_m: Optional[float] = None
    truth_apogee_m = cfg.launch_alt_m
    truth_apogee_t = 0.0
    landing_vz = 0.0

    frozen_p: Optional[float] = None
    samples: List[SensorSample] = []
    py_states: List[int] = []
    py_baro_gated: List[bool] = []
    py_drogue: List[bool] = []
    py_main: List[bool] = []
    py_alt_m: List[float] = []
    seq = 0

    for step_i in range(120_000):  # up to 1200 s
        atmo = get_atmosphere(float(r[2]))
        dcm = quat_to_dcm(q)
        cos_tilt = max(-1.0, min(1.0, float(dcm[2, 2])))
        tilt_deg = math.degrees(math.acos(cos_tilt))

        wind = cfg.wind.wind_enu(float(r[2]))
        v_rel_enu = v - wind
        speed = float(np.linalg.norm(v_rel_enu))
        mach = speed / atmo.speed_of_sound_mps
        q_dyn = 0.5 * atmo.density_kgm3 * speed * speed

        if drogue_deployed:
            mass = cfg.s2_dry_kg + (0.0 if s2_burn_t0 is not None else cfg.s2_prop_kg)
            cda = cfg.main_cd_area_m2 if main_deployed else cfg.drogue_cd_area_m2
            f_drag = -0.5 * atmo.density_kgm3 * speed * cda * v_rel_enu
            accel_enu = f_drag / mass + np.array([0.0, 0.0, -atmo.gravity_mps2])
            dw = np.zeros(3)
        else:
            if t <= cfg.s1_burn_s:
                mass = cfg.s1_dry_kg + max(0.0, cfg.s1_prop_kg * (1.0 - t / cfg.s1_burn_s)) + cfg.s2_dry_kg + cfg.s2_prop_kg
                thrust, diam, length = cfg.s1_thrust_n, cfg.s1_diam_m, cfg.s1_length_m
            elif s2_burn_t0 is not None and (t - s2_burn_t0) <= cfg.s2_burn_s:
                frac = (t - s2_burn_t0) / cfg.s2_burn_s
                mass = cfg.s2_dry_kg + max(0.0, cfg.s2_prop_kg * (1.0 - frac))
                thrust, diam, length = cfg.s2_thrust_n, cfg.s2_diam_m, cfg.s2_length_m
            else:
                mass = cfg.s2_dry_kg + (0.0 if s2_burn_t0 is not None else cfg.s2_prop_kg)
                thrust, diam, length = 0.0, cfg.s2_diam_m, cfg.s2_length_m

            area = math.pi * (diam / 2.0) ** 2
            v_rel_b = dcm.T @ v_rel_enu
            f_body = np.array([0.0, 0.0, thrust], dtype=float)
            tau_b = np.zeros(3, dtype=float)
            on_rail = np.linalg.norm(r - np.array([0.0, 0.0, cfg.launch_alt_m])) < cfg.rail_length_m and t < 2.0

            if speed > 1.0:
                v_u = v_rel_b / speed
                ax_a = max(-0.35, min(0.35, float(v_u[0])))
                ay_a = max(-0.35, min(0.35, float(v_u[1])))
                beta = math.sqrt(max(1.0, abs(mach * mach - 1.0))) if mach > 1.25 else 1.0
                cna = cfg.cn_alpha / max(1.0, 0.65 * beta)
                f_drag_b = -q_dyn * area * _cd_mach(mach, cfg.cd_scale) * v_u
                f_norm_b = np.array([-q_dyn * area * cna * ax_a, -q_dyn * area * cna * ay_a, 0.0])
                f_body += f_drag_b + f_norm_b
                if not on_rail:
                    sm_m = cfg.static_margin_cal * diam
                    tau_r = np.array([sm_m * f_norm_b[1], -sm_m * f_norm_b[0], 0.0])
                    cdamp = cfg.damping_coeff * q_dyn * area * (length ** 2) / max(speed, 10.0)
                    tau_b = tau_r + np.array([-cdamp * omega[0], -cdamp * omega[1], -0.05 * cdamp * omega[2]])

            accel_enu = (dcm @ f_body) / mass + np.array([0.0, 0.0, -atmo.gravity_mps2])
            if on_rail:
                rail_ax = dcm[:, 2]
                accel_enu = max(0.0, float(np.dot(accel_enu, rail_ax))) * rail_ax
                dw = np.zeros(3)
            else:
                i_lat = (1.0 / 12.0) * mass * (length ** 2)
                i_roll = 0.5 * mass * ((diam / 2.0) ** 2)
                i_diag = np.array([i_lat, i_lat, i_roll])
                dw = (tau_b - np.cross(omega, i_diag * omega)) / i_diag

        # Inject sensor noise + configured faults
        az_meas = float(accel_enu[2]) + rng.gauss(0.0, 0.15)
        baro_p = atmo.pressure_pa + rng.gauss(0.0, 12.0)
        for f in faults:
            if not (f.t_start <= t <= f.t_end):
                continue
            if f.fault_type == FaultType.TRANSONIC_BARO_SPIKE and (0.75 <= mach <= 1.35):
                baro_p += f.magnitude
            elif f.fault_type == FaultType.BARO_STRAT_SAT:
                baro_p = max(baro_p, f.magnitude if f.magnitude > 0 else 5500.0)
            elif f.fault_type == FaultType.BARO_STUCK_FREEZE:
                if frozen_p is None:
                    frozen_p = baro_p
                baro_p = frozen_p

        sample = SensorSample(t_s=t, accel_z_mps2=az_meas, pressure_pa=max(1.0, baro_p), tilt_deg=tilt_deg)
        tlm = fc.step(sample)

        samples.append(sample)
        py_states.append(int(tlm.state))
        py_baro_gated.append(tlm.baro_gated)
        py_drogue.append(tlm.drogue_fired)
        py_main.append(tlm.main_fired)
        py_alt_m.append(tlm.alt_m)

        # Closed-loop actuator response
        if tlm.s2_ign_cmd and s2_burn_t0 is None and not force_s2_fail:
            s2_burn_t0 = t
        if tlm.drogue_fired and not drogue_deployed:
            drogue_deployed = True
            drogue_t = t
            drogue_alt_m = float(r[2])
        if tlm.main_fired and not main_deployed:
            main_deployed = True
            main_t = t
            main_agl_m = float(r[2] - cfg.launch_alt_m)

        # 5 Hz BNEAT-TLM v1 packet stream + RF fault channel
        if step_i % 20 == 0:
            flags = (
                (int(tlm.baro_gated) << 0)
                | (int(s2_burn_t0 is not None) << 1)
                | (int(tlm.drogue_fired) << 2)
                | (int(tlm.main_fired) << 3)
            )
            wire = TelemetryPacket(
                seq=seq,
                mission_ms=int(round(t * 1000)),
                state=int(tlm.state),
                flags=flags,
                alt_m=tlm.alt_m,
                vel_z_mps=tlm.vel_z_mps,
                accel_z_g=tlm.accel_z_g,
                mach=tlm.mach,
                lat_deg=26.9124,
                lon_deg=70.9120,
                vbat_mv=7800,
            ).pack()
            seq += 1

            dropped = False
            buf = bytearray(wire)
            for f in faults:
                if not (f.t_start <= t <= f.t_end):
                    continue
                if f.fault_type == FaultType.RF_PACKET_DROP and rng.random() < f.probability:
                    dropped = True
                    break
                if f.fault_type == FaultType.RF_CRC_CORRUPTION and rng.random() < f.probability:
                    buf[rng.randint(2, 33)] ^= 0xFF
            if not dropped:
                decoder.feed(bytes(buf))

        # Step 6-DOF kinematics
        v += accel_enu * dt
        r += v * dt
        if not drogue_deployed:
            dq = 0.5 * quat_mul(q, np.array([0.0, omega[0], omega[1], omega[2]]))
            q = q + dq * dt
            q /= np.linalg.norm(q)
            omega += dw * dt

        t += dt
        if r[2] > truth_apogee_m:
            truth_apogee_m = float(r[2])
            truth_apogee_t = t
        if t > 5.0 and r[2] <= cfg.launch_alt_m:
            landing_vz = float(v[2])
            # Run 60 settled ticks so LANDED state latches cleanly
            for k in range(60):
                st_settle = SensorSample(
                    t_s=t + (k + 1) * dt,
                    accel_z_mps2=0.0,
                    pressure_pa=get_atmosphere(cfg.launch_alt_m).pressure_pa,
                    tilt_deg=0.0,
                )
                tlm_s = fc.step(st_settle)
                samples.append(st_settle)
                py_states.append(int(tlm_s.state))
                py_baro_gated.append(tlm_s.baro_gated)
                py_drogue.append(tlm_s.drogue_fired)
                py_main.append(tlm_s.main_fired)
                py_alt_m.append(tlm_s.alt_m)
            break

    return FaultRunTrace(
        name=name,
        samples=samples,
        py_states=py_states,
        py_baro_gated=py_baro_gated,
        py_drogue=py_drogue,
        py_main=py_main,
        py_alt_m=py_alt_m,
        truth_apogee_m=truth_apogee_m,
        truth_apogee_t=truth_apogee_t,
        drogue_t=drogue_t,
        drogue_alt_m=drogue_alt_m,
        main_t=main_t,
        main_agl_m=main_agl_m,
        s2_phys_ignited=(s2_burn_t0 is not None),
        s2_inhibited_tilt=fc.s2_inhibited_tilt,
        landing_vz_mps=landing_vz,
        final_state=fc.state,
        rx_ok=decoder.rx_ok,
        crc_errors=decoder.crc_errors,
        dropped_packets=decoder.dropped_packets,
    )


def get_fault_scenarios() -> List[Tuple[str, List[FaultSpec], SixDOFConfig]]:
    """All required Phase 4 fault scenarios (shared by pytest & C++20 parity harness)."""
    return [
        (
            "transonic_spike_and_strat_baro_sat",
            [
                FaultSpec(FaultType.TRANSONIC_BARO_SPIKE, magnitude=8500.0),
                FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0),
            ],
            SixDOFConfig(),
        ),
        (
            "stuck_baro_bus_freeze_ascent",
            [FaultSpec(FaultType.BARO_STUCK_FREEZE, t_start=4.0, t_end=1e9)],
            SixDOFConfig(),
        ),
        (
            "off_nominal_tilt_lockout_gt_20deg",
            [FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0)],
            SixDOFConfig(launch_elev_deg=66.0, wind=WindModel(surface_speed_mps=12.0, jet_speed_mps=35.0)),
        ),
        (
            "stage2_ignition_failure_recovery",
            [
                FaultSpec(FaultType.S2_IGNITION_FAILURE),
                FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0),
            ],
            SixDOFConfig(),
        ),
        (
            "rf_packet_drop_and_crc_corruption",
            [
                FaultSpec(FaultType.BARO_STRAT_SAT, magnitude=5500.0),
                FaultSpec(FaultType.RF_PACKET_DROP, probability=0.15),
                FaultSpec(FaultType.RF_CRC_CORRUPTION, probability=0.10),
            ],
            SixDOFConfig(),
        ),
    ]


# =============================================================================
# PYTEST SUITE
# =============================================================================

def test_pad_idle_and_false_liftoff_rejection() -> None:
    fc = FlightComputer(ground_alt_m=430.0)
    p0 = get_atmosphere(430.0).pressure_pa

    # 1. PAD_IDLE must reject 10g shock & refuse arming without continuity
    assert fc.state == FlightState.PAD_IDLE
    for i in range(15):
        tlm = fc.step(SensorSample(t_s=i * 0.01, accel_z_mps2=10.0 * G0, pressure_pa=p0))
        assert tlm.state == FlightState.PAD_IDLE
        assert not tlm.drogue_fired and not tlm.main_fired
    assert not fc.arm(continuity_ok=False)
    assert fc.state == FlightState.PAD_IDLE

    # 2. Valid continuity arms vehicle; disarm returns to PAD_IDLE
    assert fc.arm(continuity_ok=True)
    assert fc.state == FlightState.ARMED
    assert fc.disarm()
    assert fc.state == FlightState.PAD_IDLE
    assert fc.arm(continuity_ok=True)

    # 3. False liftoff: 3.2g (< 3.5g) for 200 ms must NOT latch BOOST_S1
    t = 0.20
    for _ in range(20):
        tlm = fc.step(SensorSample(t_s=t, accel_z_mps2=3.2 * G0, pressure_pa=p0))
        assert tlm.state == FlightState.ARMED
        t += 0.01

    # 4. False liftoff: 6.0g for 40 ms (< 50 ms) followed by 0g must NOT latch BOOST_S1
    for _ in range(4):
        tlm = fc.step(SensorSample(t_s=t, accel_z_mps2=6.0 * G0, pressure_pa=p0))
        assert tlm.state == FlightState.ARMED
        t += 0.01
    tlm = fc.step(SensorSample(t_s=t, accel_z_mps2=0.0, pressure_pa=p0))
    assert tlm.state == FlightState.ARMED
    t += 0.01

    # 5. Sustained 4.5g for 50 ms (5 ticks) MUST latch BOOST_S1
    for _ in range(5):
        tlm = fc.step(SensorSample(t_s=t, accel_z_mps2=4.5 * G0, pressure_pa=p0))
        t += 0.01
    assert tlm.state == FlightState.BOOST_S1


def test_transonic_spike_and_strat_baro_gating() -> None:
    name, faults, cfg = get_fault_scenarios()[0]
    tr = run_closed_loop_6dof_fault(name, faults, cfg)
    assert tr.truth_apogee_m > 30_000.0
    assert tr.drogue_t is not None and abs(tr.drogue_t - tr.truth_apogee_t) < 3.0
    assert tr.main_agl_m is not None and tr.main_agl_m <= 530.0
    assert abs(tr.landing_vz_mps) < 7.0
    assert tr.final_state == FlightState.LANDED


def test_stuck_baro_bus_freeze() -> None:
    name, faults, cfg = get_fault_scenarios()[1]
    tr = run_closed_loop_6dof_fault(name, faults, cfg)
    assert tr.drogue_t is not None and abs(tr.drogue_t - tr.truth_apogee_t) < 4.0
    assert tr.main_agl_m is not None and tr.main_agl_m <= 550.0
    assert abs(tr.landing_vz_mps) < 7.0


def test_off_nominal_tilt_lockout() -> None:
    name, faults, cfg = get_fault_scenarios()[2]
    tr = run_closed_loop_6dof_fault(name, faults, cfg)
    assert tr.s2_inhibited_tilt and (not tr.s2_phys_ignited), "Unsafe S2 ignition above 20 deg tilt!"
    assert tr.drogue_t is not None and tr.main_agl_m is not None and tr.main_agl_m <= 530.0
    assert abs(tr.landing_vz_mps) < 7.0


def test_stage2_ignition_failure_safe_recovery() -> None:
    name, faults, cfg = get_fault_scenarios()[3]
    tr = run_closed_loop_6dof_fault(name, faults, cfg)
    assert not tr.s2_phys_ignited
    assert tr.drogue_t is not None and abs(tr.drogue_t - tr.truth_apogee_t) < 4.0
    assert tr.main_agl_m is not None and tr.main_agl_m <= 530.0
    assert abs(tr.landing_vz_mps) < 7.0


def test_rf_packet_drop_and_crc_corruption() -> None:
    name, faults, cfg = get_fault_scenarios()[4]
    tr = run_closed_loop_6dof_fault(name, faults, cfg)
    assert tr.crc_errors > 0
    assert tr.dropped_packets > 0
    assert tr.rx_ok > 100
    assert tr.drogue_t is not None and tr.main_t is not None
    assert abs(tr.landing_vz_mps) < 7.0


if __name__ == "__main__":
    test_pad_idle_and_false_liftoff_rejection()
    print("[PASS] pad_idle_and_false_liftoff_rejection")
    for fn in (
        test_transonic_spike_and_strat_baro_gating,
        test_stuck_baro_bus_freeze,
        test_off_nominal_tilt_lockout,
        test_stage2_ignition_failure_safe_recovery,
        test_rf_packet_drop_and_crc_corruption,
    ):
        fn()
        print(f"[PASS] {fn.__name__}")
    print("ALL PHASE 4 ADVERSARIAL FAULT-INJECTION TESTS PASSED.")
