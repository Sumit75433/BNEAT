"""Project BNEAT: 100 Hz Flight Computer State Machine & Mach-Gated Altitude EKF (Phase 4 Hardened)."""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math
from typing import Optional

from sim.atmosphere import G0, get_atmosphere, pressure_to_altitude


class FlightState(IntEnum):
    PAD_IDLE = 0
    ARMED = 1
    BOOST_S1 = 2
    COAST_S1 = 3
    BOOST_S2 = 4
    COAST = 5
    APOGEE = 6
    DROGUE_DESCENT = 7
    MAIN_DESCENT = 8
    LANDED = 9


@dataclass
class SensorSample:
    t_s: float
    accel_z_mps2: float     # Earth-frame vertical acceleration (gravity already removed)
    pressure_pa: float      # Static barometer pressure [Pa]
    tilt_deg: float = 0.0   # Vehicle tilt from vertical [deg]
    lat_deg: float = 26.9124
    lon_deg: float = 75.7873
    vbat_mv: int = 8200


@dataclass
class FlightTelemetry:
    t_s: float
    state: FlightState
    alt_m: float
    vel_z_mps: float
    accel_z_g: float
    mach: float
    baro_gated: bool
    baro_stuck: bool
    s2_ign_cmd: bool
    s2_inhibited_tilt: bool
    drogue_fired: bool
    main_fired: bool


class AltitudeEKF:
    """2-state vertical Kalman Filter [altitude_m, vel_z_mps] with Mach, ceiling & spike gating."""

    TRANSONIC_MACH_LOW = 0.75
    TRANSONIC_MACH_HIGH = 1.35
    BARO_CEILING_ALT_M = 20_000.0
    BARO_CEILING_PA = 5500.0
    BARO_STUCK_TICKS = 6
    BARO_MAX_SLEW_M = 35.0

    def __init__(self, initial_alt_m: float, dt_s: float = 0.01) -> None:
        self.dt = dt_s
        self.h = float(initial_alt_m)
        self.v = 0.0
        self.p00 = 4.0
        self.p01 = 0.0
        self.p11 = 1.0
        self.q_accel = 1.5
        self.baro_gated = False
        self.baro_stuck = False

        self._last_p: Optional[float] = None
        self._prev_baro_alt: Optional[float] = None
        self._baro_stuck_cnt = 0

    def reset_pad(self, ground_alt_m: float) -> None:
        self.h = float(ground_alt_m)
        self.v = 0.0

    def screen_baro(self, pressure_pa: float) -> tuple[float, bool, bool]:
        if self._last_p is not None and abs(pressure_pa - self._last_p) < 1e-6:
            self._baro_stuck_cnt += 1
        else:
            self._baro_stuck_cnt = 0
        self._last_p = pressure_pa
        self.baro_stuck = self._baro_stuck_cnt >= self.BARO_STUCK_TICKS

        baro_alt = pressure_to_altitude(pressure_pa)
        baro_slew_ok = (
            self._prev_baro_alt is None
            or abs(baro_alt - self._prev_baro_alt) <= self.BARO_MAX_SLEW_M
        )
        self._prev_baro_alt = baro_alt
        return baro_alt, self.baro_stuck, baro_slew_ok

    def predict(self, accel_z_mps2: float, dt: Optional[float] = None) -> None:
        d = self.dt if dt is None else dt
        self.h = max(0.0, self.h + self.v * d + 0.5 * accel_z_mps2 * d * d)
        self.v += accel_z_mps2 * d

        d2 = d * d
        d3 = d2 * d
        d4 = d2 * d2
        self.p00 += d * (2.0 * self.p01 + d * self.p11) + 0.25 * self.q_accel * d4
        self.p01 += d * self.p11 + 0.5 * self.q_accel * d3
        self.p11 += self.q_accel * d2

    def update_baro(
        self,
        pressure_pa: float,
        baro_alt: float,
        baro_slew_ok: bool,
        in_flight: bool,
        is_descent: bool,
    ) -> float:
        atmo = get_atmosphere(self.h)
        mach = abs(self.v) / max(atmo.speed_of_sound_mps, 250.0)

        self.baro_gated = (
            (self.TRANSONIC_MACH_LOW <= mach <= self.TRANSONIC_MACH_HIGH)
            or (self.h > self.BARO_CEILING_ALT_M)
            or (pressure_pa < self.BARO_CEILING_PA)
            or self.baro_stuck
        )

        if in_flight and (not self.baro_gated) and baro_slew_ok:
            innov = baro_alt - self.h
            r_baro = 25.0
            s_var = self.p00 + r_baro
            if is_descent or abs(innov) < 4.5 * math.sqrt(s_var):
                k0 = self.p00 / s_var
                k1 = self.p01 / s_var
                self.h += k0 * innov
                self.v += k1 * innov
                self.p00 *= (1.0 - k0)
                self.p01 *= (1.0 - k0)
                self.p11 -= k1 * self.p01
        return mach


class FlightComputer:
    """Deterministic 100 Hz BNEAT Flight Software controller (bit-for-bit parity with state_machine.hpp)."""

    LIFTOFF_ACCEL_G = 3.5
    LIFTOFF_HOLD_S = 0.05
    S1_MIN_BURN_S = 1.5
    S2_MIN_BURN_S = 0.5
    BURNOUT_ACCEL_G = 0.2
    S2_COAST_DELAY_S = 4.5
    S2_IGN_TIMEOUT_S = 2.0
    S2_IGN_CONFIRM_G = 2.5
    S2_MAX_TILT_DEG = 20.0
    APOGEE_HOLD_S = 0.15
    LANDED_VEL_MPS = 1.0
    LANDED_AGL_M = 25.0
    LANDED_HOLD_S = 0.50

    def __init__(
        self,
        ground_alt_m: float = 430.0,
        main_deploy_agl_m: float = 500.0,
        two_stage: bool = True,
    ) -> None:
        self.ground_alt_m = float(ground_alt_m)
        self.main_deploy_agl_m = float(main_deploy_agl_m)
        self.two_stage = bool(two_stage)

        self.state = FlightState.PAD_IDLE
        self.ekf = AltitudeEKF(self.ground_alt_m)

        self._last_t: Optional[float] = None
        self._liftoff_hold_s = 0.0
        self._burn_s = 0.0
        self._coast_s1_s = 0.0
        self._apogee_hold_s = 0.0
        self._landed_hold_s = 0.0

        self.s2_ign_cmd = False
        self.s2_inhibited_tilt = False
        self.drogue_fired = False
        self.main_fired = False

    @property
    def h(self) -> float:
        return self.ekf.h

    @property
    def vz(self) -> float:
        return self.ekf.v

    def arm(self, continuity_ok: bool = True) -> bool:
        """Transition PAD_IDLE (0) -> ARMED (1) only if pyro continuity passes."""
        if self.state != FlightState.PAD_IDLE or not continuity_ok:
            return False
        self.state = FlightState.ARMED
        self._liftoff_hold_s = 0.0
        return True

    def disarm(self) -> bool:
        """Safe return ARMED (1) -> PAD_IDLE (0) before liftoff."""
        if self.state != FlightState.ARMED:
            return False
        self.state = FlightState.PAD_IDLE
        self._liftoff_hold_s = 0.0
        return True

    def step(self, sample: SensorSample) -> FlightTelemetry:
        dt = 0.01 if self._last_t is None else max(0.001, min(0.1, sample.t_s - self._last_t))
        self._last_t = sample.t_s

        accel_z_g = sample.accel_z_mps2 / G0
        baro_alt, baro_stuck, baro_slew_ok = self.ekf.screen_baro(sample.pressure_pa)

        in_flight = self.state not in (FlightState.PAD_IDLE, FlightState.ARMED)
        if in_flight:
            self.ekf.predict(sample.accel_z_mps2, dt)
        else:
            self.ekf.reset_pad(self.ground_alt_m)

        is_descent = self.state in (
            FlightState.DROGUE_DESCENT,
            FlightState.MAIN_DESCENT,
            FlightState.LANDED,
        )
        mach_est = self.ekf.update_baro(
            sample.pressure_pa, baro_alt, baro_slew_ok, in_flight, is_descent
        )

        agl = self.ekf.h - self.ground_alt_m

        if self.state == FlightState.PAD_IDLE:
            pass

        elif self.state == FlightState.ARMED:
            if accel_z_g > self.LIFTOFF_ACCEL_G:
                self._liftoff_hold_s += dt
                if self._liftoff_hold_s >= (self.LIFTOFF_HOLD_S - 1e-9):
                    self.state = FlightState.BOOST_S1
                    self._burn_s = 0.0
                    self.ekf.v += sample.accel_z_mps2 * self._liftoff_hold_s
            else:
                self._liftoff_hold_s = 0.0

        elif self.state == FlightState.BOOST_S1:
            self._burn_s += dt
            if self._burn_s >= (self.S1_MIN_BURN_S - 1e-9) and accel_z_g < self.BURNOUT_ACCEL_G:
                if self.two_stage:
                    self.state = FlightState.COAST_S1
                    self._coast_s1_s = 0.0
                    self._apogee_hold_s = 0.0
                else:
                    self.state = FlightState.COAST
                    self._apogee_hold_s = 0.0

        elif self.state == FlightState.COAST_S1:
            self._coast_s1_s += dt
            if self.ekf.v <= 0.0:
                self._apogee_hold_s += dt
                if self._apogee_hold_s >= (self.APOGEE_HOLD_S - 1e-9):
                    self.state = FlightState.APOGEE
                    self.drogue_fired = True
            else:
                self._apogee_hold_s = 0.0

            if self.state == FlightState.COAST_S1:
                if (not self.s2_ign_cmd) and (not self.s2_inhibited_tilt) and (
                    self._coast_s1_s >= (self.S2_COAST_DELAY_S - 1e-9)
                ):
                    if sample.tilt_deg >= self.S2_MAX_TILT_DEG:
                        self.s2_inhibited_tilt = True
                        self.state = FlightState.COAST
                        self._apogee_hold_s = 0.0
                    else:
                        self.s2_ign_cmd = True

                if self.state == FlightState.COAST_S1 and not self.s2_inhibited_tilt:
                    if self._coast_s1_s >= 1.0 and accel_z_g > self.S2_IGN_CONFIRM_G:
                        if sample.tilt_deg >= self.S2_MAX_TILT_DEG:
                            self.s2_inhibited_tilt = True
                            self.state = FlightState.COAST
                            self._apogee_hold_s = 0.0
                        else:
                            self.s2_ign_cmd = True
                            self.state = FlightState.BOOST_S2
                            self._burn_s = 0.0
                    elif self._coast_s1_s >= (self.S2_COAST_DELAY_S + self.S2_IGN_TIMEOUT_S - 1e-9):
                        self.state = FlightState.COAST
                        self._apogee_hold_s = 0.0

        elif self.state == FlightState.BOOST_S2:
            self._burn_s += dt
            if self._burn_s >= (self.S2_MIN_BURN_S - 1e-9) and accel_z_g < self.BURNOUT_ACCEL_G:
                self.state = FlightState.COAST
                self._apogee_hold_s = 0.0

        elif self.state == FlightState.COAST:
            if self.ekf.v <= 0.0:
                self._apogee_hold_s += dt
                if self._apogee_hold_s >= (self.APOGEE_HOLD_S - 1e-9):
                    self.state = FlightState.APOGEE
                    self.drogue_fired = True
            else:
                self._apogee_hold_s = 0.0

        elif self.state == FlightState.APOGEE:
            self.state = FlightState.DROGUE_DESCENT

        elif self.state == FlightState.DROGUE_DESCENT:
            baro_agl = baro_alt - self.ground_alt_m
            baro_backup = (not self.ekf.baro_gated) and baro_slew_ok and (baro_agl <= self.main_deploy_agl_m)
            if agl <= self.main_deploy_agl_m or baro_backup:
                self.state = FlightState.MAIN_DESCENT
                self.main_fired = True
                self._landed_hold_s = 0.0

        elif self.state == FlightState.MAIN_DESCENT:
            if abs(self.ekf.v) < self.LANDED_VEL_MPS and agl < self.LANDED_AGL_M:
                self._landed_hold_s += dt
                if self._landed_hold_s >= (self.LANDED_HOLD_S - 1e-9):
                    self.state = FlightState.LANDED
            else:
                self._landed_hold_s = 0.0

        elif self.state == FlightState.LANDED:
            pass

        return FlightTelemetry(
            t_s=sample.t_s,
            state=self.state,
            alt_m=self.ekf.h,
            vel_z_mps=self.ekf.v,
            accel_z_g=accel_z_g,
            mach=mach_est,
            baro_gated=self.ekf.baro_gated,
            baro_stuck=baro_stuck,
            s2_ign_cmd=self.s2_ign_cmd,
            s2_inhibited_tilt=self.s2_inhibited_tilt,
            drogue_fired=self.drogue_fired,
            main_fired=self.main_fired,
        )
