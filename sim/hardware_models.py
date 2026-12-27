"""Project BNEAT Phase 6 — Integrated Propulsion, Sensor, Power & Recovery Hardware Models."""
from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Tuple
import numpy as np
from sim.atmosphere import G0, get_atmosphere


@dataclass(frozen=True)
class MotorModel:
    """Solid rocket motor with ignition transient, tail-off, and nozzle altitude compensation."""
    prop_mass_kg: float
    burn_time_s: float
    avg_sl_thrust_n: float
    nozzle_exit_area_m2: float = 0.0021   # ~52 mm exit diameter
    ignition_ramp_s: float = 0.12
    tailoff_s: float = 0.35

    def __post_init__(self) -> None:
        if self.burn_time_s <= 0.0:
            raise ValueError(f"burn_time_s must be > 0, got {self.burn_time_s}")
        if self.ignition_ramp_s < 0.0 or self.tailoff_s < 0.0:
            raise ValueError("ignition_ramp_s and tailoff_s must be >= 0")
        if self.burn_time_s < self.ignition_ramp_s + self.tailoff_s:
            raise ValueError(
                f"burn_time_s ({self.burn_time_s}) must be >= "
                f"ignition_ramp_s + tailoff_s ({self.ignition_ramp_s + self.tailoff_s})"
            )

    def thrust_and_mdot(self, t_burn_s: float, alt_m: float) -> Tuple[float, float]:
        if t_burn_s < 0.0 or t_burn_s > self.burn_time_s:
            return 0.0, 0.0

        raw_plateau_s = self.burn_time_s - self.ignition_ramp_s - self.tailoff_s
        plateau_s = 0.0 if raw_plateau_s <= 1e-9 * max(1.0, self.burn_time_s) else raw_plateau_s
        p_start = 1.08 if plateau_s > 0.0 else 1.0
        p_end = 0.92 if plateau_s > 0.0 else 1.0
        t_tailoff_start = self.ignition_ramp_s + plateau_s

        # C0-continuous piecewise-linear thrust shape
        if self.ignition_ramp_s > 0.0 and t_burn_s < self.ignition_ramp_s:
            shape = p_start * (t_burn_s / self.ignition_ramp_s)
        elif self.tailoff_s > 0.0 and t_burn_s > t_tailoff_start:
            shape = p_end * max(0.0, (self.burn_time_s - t_burn_s) / self.tailoff_s)
        elif plateau_s > 0.0:
            frac = (t_burn_s - self.ignition_ramp_s) / plateau_s
            shape = p_start + (p_end - p_start) * frac
        else:
            shape = 1.0

        # Normalize by exact analytical integral so total SL impulse == avg_sl_thrust_n * burn_time_s
        # and total propellant burned == prop_mass_kg
        area_s = (
            0.5 * p_start * self.ignition_ramp_s
            + 0.5 * (p_start + p_end) * plateau_s
            + 0.5 * p_end * self.tailoff_s
        )
        norm_shape = shape * (self.burn_time_s / area_s) if area_s > 0.0 else 0.0

        p_amb = get_atmosphere(alt_m).pressure_pa
        p_sl = 101325.0
        # Exact nozzle pressure-thrust altitude gain: Ae * (P_SL - P_amb)
        alt_scale = 1.0 if shape > 0.15 else (shape / 0.15)
        f_alt_gain = self.nozzle_exit_area_m2 * max(0.0, p_sl - p_amb) * alt_scale
        thrust_n = self.avg_sl_thrust_n * norm_shape + f_alt_gain
        mdot_kgps = (self.prop_mass_kg / self.burn_time_s) * norm_shape
        return thrust_n, mdot_kgps


class Icm42688PHardwareModel:
    """Realistic ICM-42688-P sensor model (bias, scale, misalignment, noise, 16-bit quant, ±16g clip)."""

    ACCEL_LSB_G = 1.0 / 2048.0
    GYRO_LSB_DPS = 1.0 / 16.4

    def __init__(self, seed: int = 2026) -> None:
        self.rng = random.Random(seed)
        self.accel_bias_g = np.array([self.rng.gauss(0.0, 0.015) for _ in range(3)])
        self.gyro_bias_dps = np.array([self.rng.gauss(0.0, 0.25) for _ in range(3)])
        self.scale_err = 1.0 + self.rng.gauss(0.0, 0.004)
        # Small 0.3 deg cross-axis mounting misalignment
        eps = math.radians(0.3)
        self.misalign = np.array([[1.0, eps, -eps], [-eps, 1.0, eps], [eps, -eps, 1.0]])

    def sample(
        self,
        spec_force_body_g: np.ndarray,
        omega_body_dps: np.ndarray,
        temp_c: float = 25.0,
    ) -> Tuple[np.ndarray, np.ndarray, bool]:
        # Thermal bias drift (~0.15 mg/C accel, ~0.005 dps/C gyro)
        dt_c = temp_c - 25.0
        a_true = self.scale_err * (self.misalign @ spec_force_body_g) + self.accel_bias_g + 1.5e-4 * dt_c
        g_true = self.scale_err * (self.misalign @ omega_body_dps) + self.gyro_bias_dps + 0.005 * dt_c

        a_noisy = a_true + np.array([self.rng.gauss(0.0, 0.008) for _ in range(3)])
        g_noisy = g_true + np.array([self.rng.gauss(0.0, 0.06) for _ in range(3)])

        saturated = bool(np.any(np.abs(a_noisy) >= 15.98))

        # Signed 16-bit ADC quantization & clamp to [-32768, 32767] counts
        a_counts = np.clip(np.round(a_noisy / self.ACCEL_LSB_G), -32768, 32767)
        g_counts = np.clip(np.round(g_noisy / self.GYRO_LSB_DPS), -32768, 32767)
        a_quant = a_counts * self.ACCEL_LSB_G
        g_quant = g_counts * self.GYRO_LSB_DPS
        return a_quant, g_quant, saturated


class Ms5611HardwareModel:
    """MS5611 barometer with transonic static-port shock error and stratospheric floor."""

    def __init__(self, seed: int = 2027, floor_pa: float = 2500.0) -> None:
        self.rng = random.Random(seed)
        self.floor_pa = floor_pa
        self.offset_pa = self.rng.gauss(0.0, 18.0)

    def sample(self, alt_m: float, mach: float, q_dyn_pa: float) -> float:
        p_true = get_atmosphere(alt_m).pressure_pa
        # Transonic static-port pressure coefficient error around Mach 0.8-1.25
        port_err_pa = 0.0
        if 0.78 <= mach <= 1.28:
            bell = math.exp(-0.5 * ((mach - 1.02) / 0.10) ** 2)
            port_err_pa = 0.06 * q_dyn_pa * bell

        p_meas = max(self.floor_pa, p_true + self.offset_pa + port_err_pa + self.rng.gauss(0.0, 10.0))
        return round(p_meas, 1)  # 0.01 mbar (1 Pa) resolution


class AvionicsPowerAndRecoveryModel:
    """2S LiPo battery bus sag + e-match ignition delay + parachute inflation ramp."""

    def __init__(self, v_oc_mv: float = 8200.0, r_int_ohm: float = 0.12) -> None:
        self.v_oc_mv = v_oc_mv
        self.r_int_ohm = r_int_ohm
        self.mah_used = 0.0

    def step_battery_mv(self, dt_s: float, pyro_firing: bool, lora_tx: bool) -> int:
        i_amp = 0.22 + (0.14 if lora_tx else 0.0) + (3.2 if pyro_firing else 0.0)
        self.mah_used += (i_amp * 1000.0) * (dt_s / 3600.0)
        # Gentle LiPo discharge curve + ohmic sag under pyro load
        v_sag_mv = i_amp * self.r_int_ohm * 1000.0
        v_drop_mv = 0.45 * self.mah_used
        return max(6000, int(round(self.v_oc_mv - v_drop_mv - v_sag_mv)))

    @staticmethod
    def chute_cda(t_since_cmd_s: float, target_cda_m2: float, delay_s: float = 0.03, inflate_s: float = 0.8) -> float:
        """Smooth S-curve parachute inflation after e-match ignition delay."""
        if t_since_cmd_s < delay_s:
            return 0.0
        u = min(1.0, (t_since_cmd_s - delay_s) / max(0.05, inflate_s))
        return target_cda_m2 * (u * u * (3.0 - 2.0 * u))
