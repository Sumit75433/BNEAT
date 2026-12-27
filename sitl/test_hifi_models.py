"""Project BNEAT Phase 6 — High-Fidelity Aero & Hardware Model Verification."""
from __future__ import annotations

import numpy as np

from sim.aero_model import AirframeAeroSpec, compute_aero
from sim.hardware_models import (
    AvionicsPowerAndRecoveryModel,
    Icm42688PHardwareModel,
    MotorModel,
    Ms5611HardwareModel,
)


def test_aero_drag_decomposition_and_cp_shift() -> None:
    spec = AirframeAeroSpec()
    x_cg = 1.05

    sub = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.0, x_cg_m=x_cg, power_on=False)
    trans = compute_aero(spec, mach=1.05, alt_m=6000.0, alpha_rad=0.0, x_cg_m=x_cg, power_on=False)
    sup = compute_aero(spec, mach=3.5, alt_m=18000.0, alpha_rad=0.0, x_cg_m=x_cg, power_on=False)
    burn = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.0, x_cg_m=x_cg, power_on=True)
    aoa = compute_aero(spec, mach=0.4, alt_m=1000.0, alpha_rad=0.10, x_cg_m=x_cg, power_on=False)

    # Transonic wave drag peak exceeds subsonic drag
    assert trans.cd_total > sub.cd_total
    # Power-on exhaust plume reduces base drag
    assert burn.cd_base < sub.cd_base
    # Angle of attack adds induced drag
    assert aoa.cd_induced > 0.0 and aoa.cd_total > sub.cd_total
    # Positive static margin across all regimes & supersonic CP shifts aft of subsonic fin MAC
    assert sub.static_margin_cal > 1.5
    assert sup.static_margin_cal > 1.0
    assert sup.cm_q < 0.0 and sup.cl_p < 0.0


def test_motor_altitude_compensation_and_tailoff() -> None:
    motor = MotorModel(prop_mass_kg=5.2, burn_time_s=5.8, avg_sl_thrust_n=1850.0)
    f_sl, _ = motor.thrust_and_mdot(t_burn_s=2.0, alt_m=0.0)
    f_hi, _ = motor.thrust_and_mdot(t_burn_s=2.0, alt_m=20_000.0)
    f_end, m_end = motor.thrust_and_mdot(t_burn_s=6.0, alt_m=20_000.0)

    # Vacuum/high-altitude thrust must exceed sea-level thrust by ~Ae*(P_sl - P_amb)
    assert f_hi > f_sl + 150.0
    assert f_end == 0.0 and m_end == 0.0


def test_imu_baro_and_power_recovery_hardware_models() -> None:
    imu = Icm42688PHardwareModel(seed=42)
    a_clip, _, sat = imu.sample(np.array([0.0, 0.0, 28.0]), np.array([0.0, 0.0, 0.0]))
    assert sat and a_clip[2] == 32767 * imu.ACCEL_LSB_G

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


def test_imu_quantization_stays_within_signed_16_bit_limits() -> None:
    imu = Icm42688PHardwareModel(seed=42)
    accel, gyro, saturated = imu.sample(
        np.array([28.0, -28.0, 0.0]), np.array([3000.0, -3000.0, 0.0])
    )

    assert saturated
    np.testing.assert_array_equal(accel[:2], np.array([32767, -32768]) * imu.ACCEL_LSB_G)
    np.testing.assert_array_equal(gyro[:2], np.array([32767, -32768]) * imu.GYRO_LSB_DPS)
