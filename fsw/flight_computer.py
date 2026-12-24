"""Project BNEAT: 100 Hz Flight Computer State Machine & Mach-Gated Altitude EKF."""
from dataclasses import dataclass
from enum import IntEnum
from sim.atmosphere import get_atmosphere, pressure_to_altitude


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
    drogue_fired: bool
    main_fired: bool


class AltitudeEKF:
    """2-state vertical Kalman Filter [altitude_m, vel_z_mps] with Mach & high-alt baro gating."""

    def __init__(self, initial_alt_m: float, dt_s: float = 0.01):
        self.dt = dt_s
        self.h = initial_alt_m
        self.v = 0.0
        self.p00 = 1.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 0.5
        self.q_accel = 0.35
        self.baro_gated = False

    def predict(self, accel_z_mps2: float) -> None:
        dt = self.dt
        self.h += self.v * dt + 0.5 * accel_z_mps2 * dt * dt
        self.v += accel_z_mps2 * dt

        p00 = self.p00 + dt * (self.p10 + self.p01) + dt * dt * self.p11 + 0.25 * (dt ** 4) * self.q_accel
        p01 = self.p01 + dt * self.p11 + 0.5 * (dt ** 3) * self.q_accel
        p10 = self.p10 + dt * self.p11 + 0.5 * (dt ** 3) * self.q_accel
        p11 = self.p11 + (dt ** 2) * self.q_accel
        self.p00, self.p01, self.p10, self.p11 = p00, p01, p10, p11

    def update_baro(self, pressure_pa: float) -> float:
        atmo = get_atmosphere(self.h)
        mach = abs(self.v) / atmo.speed_of_sound_mps
        z_baro = pressure_to_altitude(pressure_pa)

        # Hard-gate barometer during transonic shock (M 0.75-1.35) or above 20 km ceiling
        in_transonic = 0.75 <= mach <= 1.35
        high_alt = self.h > 20000.0 or pressure_pa < 5500.0
        self.baro_gated = in_transonic or high_alt
        if self.baro_gated:
            return mach

        r_baro = 4.0  # ~2 m std dev below 20 km subsonic
        y = z_baro - self.h
        s = self.p00 + r_baro
        k0 = self.p00 / s
        k1 = self.p10 / s

        self.h += k0 * y
        self.v += k1 * y

        p00 = (1.0 - k0) * self.p00
        p01 = (1.0 - k0) * self.p01
        p10 = self.p10 - k1 * self.p00
        p11 = self.p11 - k1 * self.p01
        self.p00, self.p01, self.p10, self.p11 = p00, p01, p10, p11
        return mach


class FlightComputer:
    """Deterministic 100 Hz BNEAT Flight Software controller."""

    def __init__(self, ground_alt_m: float = 430.0, main_deploy_agl_m: float = 500.0, two_stage: bool = True):
        self.ground_alt_m = ground_alt_m
        self.main_deploy_agl_m = main_deploy_agl_m
        self.two_stage = two_stage
        self.state = FlightState.ARMED
        self.ekf = AltitudeEKF(ground_alt_m)
        self.drogue_fired = False
        self.main_fired = False

        self._launch_ticks = 0
        self._apogee_ticks = 0
        self._landed_ticks = 0
        self._state_enter_t = 0.0

    def step(self, sample: SensorSample) -> FlightTelemetry:
        self.ekf.predict(sample.accel_z_mps2)
        mach = self.ekf.update_baro(sample.pressure_pa)
        az_g = sample.accel_z_mps2 / 9.80665
        agl = self.ekf.h - self.ground_alt_m

        if self.state == FlightState.ARMED:
            if az_g > 3.5:
                self._launch_ticks += 1
                if self._launch_ticks >= 5:
                    self.state = FlightState.BOOST_S1
                    self._state_enter_t = sample.t_s
            else:
                self._launch_ticks = 0

        elif self.state == FlightState.BOOST_S1:
            if (sample.t_s - self._state_enter_t) > 1.5 and az_g < 0.2:
                self.state = FlightState.COAST_S1 if self.two_stage else FlightState.COAST
                self._state_enter_t = sample.t_s

        elif self.state == FlightState.COAST_S1:
            if az_g > 2.5:
                self.state = FlightState.BOOST_S2
                self._state_enter_t = sample.t_s

        elif self.state == FlightState.BOOST_S2:
            if (sample.t_s - self._state_enter_t) > 1.5 and az_g < 0.2:
                self.state = FlightState.COAST
                self._state_enter_t = sample.t_s

        elif self.state == FlightState.COAST:
            if self.ekf.v <= 0.0 and (sample.t_s - self._state_enter_t) > 5.0:
                self._apogee_ticks += 1
                if self._apogee_ticks >= 15:
                    self.state = FlightState.APOGEE
                    self.drogue_fired = True
                    self._state_enter_t = sample.t_s
            else:
                self._apogee_ticks = 0

        elif self.state == FlightState.APOGEE:
            self.state = FlightState.DROGUE_DESCENT
            self._state_enter_t = sample.t_s

        elif self.state == FlightState.DROGUE_DESCENT:
            if agl <= self.main_deploy_agl_m and self.ekf.v < -2.0:
                self.main_fired = True
                self.state = FlightState.MAIN_DESCENT
                self._state_enter_t = sample.t_s

        elif self.state == FlightState.MAIN_DESCENT:
            if agl < 25.0 and abs(self.ekf.v) < 1.0:
                self._landed_ticks += 1
                if self._landed_ticks >= 50:
                    self.state = FlightState.LANDED
            else:
                self._landed_ticks = 0

        return FlightTelemetry(
            t_s=sample.t_s,
            state=self.state,
            alt_m=self.ekf.h,
            vel_z_mps=self.ekf.v,
            accel_z_g=az_g,
            mach=mach,
            baro_gated=self.ekf.baro_gated,
            drogue_fired=self.drogue_fired,
            main_fired=self.main_fired,
        )
