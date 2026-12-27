"""Project BNEAT Phase 6 — High-Fidelity Aero & Hardware Model Verification."""
from __future__ import annotations

import numpy as np
import pytest

from sim.aero_model import AirframeAeroSpec, compute_aero
from sim.hardware_models import (
    AvionicsPowerAndRecoveryModel,
    Icm42688PHardwareModel,
    MotorModel,
    Ms5611HardwareModel,
)


def test_aero_drag_decomposition_and_cp_shift() -> None:
    spec = AirframeAeroSpec()
    x_cg_loaded = 1.05   # Loaded sustainer CG at subsonic/transonic flight
    x_cg_burnout = 0.85  # Forward-shifted dry CG after aft propellant burnout (Mach 3.5)

    sub = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.0, x_cg_m=x_cg_loaded, power_on=False)
    trans = compute_aero(spec, mach=1.05, alt_m=6000.0, alpha_rad=0.0, x_cg_m=x_cg_loaded, power_on=False)
    sup = compute_aero(spec, mach=3.5, alt_m=18000.0, alpha_rad=0.0, x_cg_m=x_cg_burnout, power_on=False)
    burn = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.0, x_cg_m=x_cg_loaded, power_on=True)
    aoa = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.10, x_cg_m=x_cg_loaded, power_on=False)

    # Transonic wave drag peak exceeds subsonic drag
    assert trans.cd_total > sub.cd_total
    # Power-on exhaust plume reduces base drag
    assert burn.cd_base < sub.cd_base
    # Angle of attack adds induced drag
    assert aoa.cd_induced > 0.0 and aoa.cd_total > sub.cd_total
    # Positive static margin at both loaded subsonic and burnout supersonic conditions
    assert sub.static_margin_cal > 1.5
    assert sup.static_margin_cal > 1.0
    assert sup.cm_q < 0.0 and sup.cl_p < 0.0


def test_aero_mach_boundary_continuity() -> None:
    spec = AirframeAeroSpec()
    eps = 1e-4

    # Wave drag continuity at M=0.80 and M=1.10
    a_080_lo = compute_aero(spec, mach=0.80 - eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
    a_080_hi = compute_aero(spec, mach=0.80 + eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
    assert abs(a_080_hi.cd_wave - a_080_lo.cd_wave) < 1e-4

    a_110_lo = compute_aero(spec, mach=1.10 - eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
    a_110_hi = compute_aero(spec, mach=1.10 + eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
    assert abs(a_110_hi.cd_wave - a_110_lo.cd_wave) < 1e-3

    # Fin lift-slope & CP continuity at M=0.85 and M=1.25
    for m_b in (0.85, 1.25):
        lo = compute_aero(spec, mach=m_b - eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
        hi = compute_aero(spec, mach=m_b + eps, alt_m=5000.0, alpha_rad=0.0, x_cg_m=0.95)
        assert abs(hi.cn_alpha - lo.cn_alpha) < 1e-2
        assert abs(hi.x_cp_m - lo.x_cp_m) < 1e-3


def test_motor_altitude_compensation_continuity_and_normalization() -> None:
    with pytest.raises(ValueError):
        MotorModel(prop_mass_kg=1.0, burn_time_s=0.2, avg_sl_thrust_n=1000.0)

    motor = MotorModel(prop_mass_kg=5.2, burn_time_s=5.8, avg_sl_thrust_n=1850.0)
    f_sl, _ = motor.thrust_and_mdot(t_burn_s=2.0, alt_m=0.0)
    f_hi, _ = motor.thrust_and_mdot(t_burn_s=2.0, alt_m=20_000.0)
    f_end, m_end = motor.thrust_and_mdot(t_burn_s=6.0, alt_m=20_000.0)

    assert f_hi > f_sl + 150.0
    assert f_end == 0.0 and m_end == 0.0

    # Continuity across ignition-ramp (0.12 s) and tail-off (5.45 s) boundaries
    for t_b in (motor.ignition_ramp_s, motor.burn_time_s - motor.tailoff_s):
        f_lo, m_lo = motor.thrust_and_mdot(t_b - 1e-4, alt_m=0.0)
        f_hi_b, m_hi_b = motor.thrust_and_mdot(t_b + 1e-4, alt_m=0.0)
        assert abs(f_hi_b - f_lo) < 5.0
        assert abs(m_hi_b - m_lo) < 1e-2

    # Numerical integration matches configured sea-level impulse and propellant mass
    ts = np.linspace(0.0, motor.burn_time_s, 5801)
    vals = [motor.thrust_and_mdot(float(t), alt_m=0.0) for t in ts]
    impulse_ns = float(np.trapezoid([v[0] for v in vals], ts))
    prop_kg = float(np.trapezoid([v[1] for v in vals], ts))
    assert abs(impulse_ns - motor.avg_sl_thrust_n * motor.burn_time_s) < 5.0
    assert abs(prop_kg - motor.prop_mass_kg) < 1e-3


def test_imu_baro_and_power_recovery_hardware_models() -> None:
    imu = Icm42688PHardwareModel(seed=42)

    # Signed 16-bit upper & lower rail clamp checks (accel & gyro)
    a_pos, g_pos, sat_pos = imu.sample(np.array([0.0, 0.0, 28.0]), np.array([0.0, 0.0, 3000.0]))
    a_neg, g_neg, sat_neg = imu.sample(np.array([0.0, 0.0, -28.0]), np.array([0.0, 0.0, -3000.0]))
    assert sat_pos and sat_neg
    assert abs(a_pos[2] - 32767 * imu.ACCEL_LSB_G) < 0.25 * imu.ACCEL_LSB_G
    assert abs(a_neg[2] - (-32768 * imu.ACCEL_LSB_G)) < 0.25 * imu.ACCEL_LSB_G
    assert abs(g_pos[2] - 32767 * imu.GYRO_LSB_DPS) < 0.25 * imu.GYRO_LSB_DPS
    assert abs(g_neg[2] - (-32768 * imu.GYRO_LSB_DPS)) < 0.25 * imu.GYRO_LSB_DPS

    baro = Ms5611HardwareModel(seed=42, floor_pa=2500.0)
    p_strat = baro.sample(alt_m=35_000.0, mach=2.0, q_dyn_pa=5000.0)
    assert p_strat >= 2500.0

    pwr = AvionicsPowerAndRecoveryModel()
    v_idle = pwr.step_battery_mv(0.01, pyro_firing=False, lora_tx=False)
    v_fire = pwr.step_battery_mv(0.01, pyro_firing=True, lora_tx=True)
    assert v_fire < v_idle - 300  # Real ~3.2 A pyro bus sag

    assert pwr.chute_cda(0.01, 4.2) == 0.0
    assert 0.0 < pwr.chute_cda(0.40, 4.2) < 4.2
    assert pwr.chute_cda(1.20, 4.2) == 4.2
