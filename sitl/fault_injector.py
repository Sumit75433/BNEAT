"""Project BNEAT Phase 4 — Fault-Injection Middleware for Real FSW & Telemetry."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
import random
from typing import List, Optional

from fsw.flight_computer import SensorSample
from sim.atmosphere import G0, get_atmosphere
from sim.trajectory_sim import SimStep


class FaultType(Enum):
    TRANSONIC_BARO_SPIKE = auto()   # Shock spike inside Mach 0.75–1.35 (Pa)
    BARO_STRAT_CEILING   = auto()   # MEMS saturation floor (Pa, default 2500 Pa)
    BARO_BUS_FREEZE      = auto()   # Frozen SPI/I2C pressure register
    BARO_SINGLE_GLITCH   = auto()   # Periodic corrupted barometer readout (Pa)
    IMU_16G_CLIP         = auto()   # Realistic ICM-42688-P ±16 g specific-force clip
    IMU_BIAS_STEP        = auto()   # Sudden accel bias shift (m/s^2)
    IMU_DROPOUT_ZERO     = auto()   # SPI bus timeout returning 0.0 m/s^2
    RF_PACKET_DROP       = auto()   # LoRa downlink dropout
    RF_CRC_CORRUPTION    = auto()   # Bit/byte corruption inside 36-byte wire frame


@dataclass(frozen=True)
class FaultSpec:
    fault_type: FaultType
    t_start: float = 0.0
    t_end: float = 1e9
    magnitude: float = 0.0
    probability: float = 1.0


class FaultInjector:
    """Transforms clean SimStep truth into adversarial SensorSample + corrupted RF frames."""

    def __init__(self, faults: List[FaultSpec], seed: int = 42) -> None:
        self.faults = faults
        self.rng = random.Random(seed)
        self._frozen_p: Optional[float] = None

    def make_sensor_sample(self, s: SimStep) -> SensorSample:
        atmo = get_atmosphere(s.z)
        az = s.az + self.rng.gauss(0.0, 0.15)
        baro_p = atmo.pressure_pa + self.rng.gauss(0.0, 12.0)

        for f in self.faults:
            if not (f.t_start <= s.t <= f.t_end):
                continue
            if f.probability < 1.0 and self.rng.random() > f.probability:
                continue

            if f.fault_type == FaultType.TRANSONIC_BARO_SPIKE:
                if 0.75 <= s.mach <= 1.35:
                    baro_p += f.magnitude

            elif f.fault_type == FaultType.BARO_STRAT_CEILING:
                floor_pa = f.magnitude if f.magnitude > 0.0 else 2500.0
                baro_p = max(baro_p, floor_pa)

            elif f.fault_type == FaultType.BARO_BUS_FREEZE:
                if self._frozen_p is None:
                    self._frozen_p = baro_p
                baro_p = self._frozen_p

            elif f.fault_type == FaultType.BARO_SINGLE_GLITCH:
                baro_p += f.magnitude

            elif f.fault_type == FaultType.IMU_16G_CLIP:
                # Clip specific force (s.az + g) at ±limit*g, convert back to Earth-frame az
                limit_mps2 = (f.magnitude if f.magnitude > 0.0 else 16.0) * G0
                spec_force = max(-limit_mps2, min(limit_mps2, az + G0))
                az = spec_force - G0

            elif f.fault_type == FaultType.IMU_BIAS_STEP:
                az += f.magnitude

            elif f.fault_type == FaultType.IMU_DROPOUT_ZERO:
                az = 0.0

        return SensorSample(t_s=s.t, accel_z_mps2=az, pressure_pa=max(1.0, baro_p))

    def corrupt_rf_frame(self, wire36: bytes, t_s: float) -> Optional[bytes]:
        buf = bytearray(wire36)
        for f in self.faults:
            if not (f.t_start <= t_s <= f.t_end):
                continue
            if f.fault_type == FaultType.RF_PACKET_DROP and self.rng.random() < f.probability:
                return None
            if f.fault_type == FaultType.RF_CRC_CORRUPTION and self.rng.random() < f.probability:
                buf[self.rng.randint(2, 33)] ^= 0xFF
        return bytes(buf)
