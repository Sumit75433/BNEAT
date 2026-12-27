"""Project BNEAT Phase 8 — Range Safety Officer (RSO) Interface, Ballistic IIP & FTS Gating."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import List, Tuple

G0 = 9.80665


class RangeStatus(str, Enum):
    GREEN = "GREEN"
    CAUTION = "CAUTION"
    VIOLATION_FTS_RECOMMENDED = "VIOLATION_FTS_RECOMMENDED"
    FTS_TERMINATED = "FTS_TERMINATED"


@dataclass(frozen=True)
class KeepOutZone:
    name: str
    east_km: float
    north_km: float
    radius_km: float


@dataclass(frozen=True)
class RangeSafetyAssessment:
    status: RangeStatus
    iip_east_km: float
    iip_north_km: float
    iip_range_km: float
    reason: str


def predict_ballistic_iip_km(
    pos_enu_m: Tuple[float, float, float],
    vel_enu_mps: Tuple[float, float, float],
    ground_alt_m: float = 430.0,
) -> Tuple[float, float]:
    """Vacuum ballistic Instantaneous Impact Point (IIP) in (East_km, North_km)."""
    x_e, y_n, z_u = pos_enu_m
    vx, vy, vz = vel_enu_mps
    h_agl = max(0.0, z_u - ground_alt_m)
    # Time to impact: h_agl + vz*t - 0.5*g*t^2 = 0
    disc = vz * vz + 2.0 * G0 * h_agl
    t_imp = (vz + math.sqrt(max(0.0, disc))) / G0
    return (x_e + vx * t_imp) / 1000.0, (y_n + vy * t_imp) / 1000.0


class RangeSafetySystem:
    """Real-time RSO flight corridor monitor and FTS state machine."""

    def __init__(
        self,
        keep_in_radius_km: float = 50.0,
        caution_margin_km: float = 5.0,
        keep_out_zones: List[KeepOutZone] | None = None,
        ground_alt_m: float = 430.0,
    ) -> None:
        self.keep_in_radius_km = keep_in_radius_km
        self.caution_margin_km = caution_margin_km
        self.keep_out_zones = keep_out_zones or []
        self.ground_alt_m = ground_alt_m
        self.terminated = False

    def evaluate(
        self,
        pos_enu_m: Tuple[float, float, float],
        vel_enu_mps: Tuple[float, float, float],
    ) -> RangeSafetyAssessment:
        inputs_finite = (
            all(math.isfinite(v) for v in pos_enu_m)
            and all(math.isfinite(v) for v in vel_enu_mps)
            and math.isfinite(self.ground_alt_m)
        )

        if self.terminated:
            if inputs_finite:
                iip_e, iip_n = predict_ballistic_iip_km(pos_enu_m, vel_enu_mps, self.ground_alt_m)
                iip_r = math.hypot(iip_e, iip_n)
            else:
                iip_e = iip_n = iip_r = math.nan
            return RangeSafetyAssessment(RangeStatus.FTS_TERMINATED, iip_e, iip_n, iip_r, "FTS already executed")

        if not inputs_finite:
            return RangeSafetyAssessment(
                RangeStatus.VIOLATION_FTS_RECOMMENDED,
                math.nan,
                math.nan,
                math.nan,
                "Invalid non-finite telemetry",
            )

        iip_e, iip_n = predict_ballistic_iip_km(pos_enu_m, vel_enu_mps, self.ground_alt_m)
        iip_r = math.hypot(iip_e, iip_n)
        if not (math.isfinite(iip_e) and math.isfinite(iip_n) and math.isfinite(iip_r)):
            return RangeSafetyAssessment(
                RangeStatus.VIOLATION_FTS_RECOMMENDED,
                math.nan,
                math.nan,
                math.nan,
                "Non-finite IIP prediction",
            )

        for zone in self.keep_out_zones:
            dist = math.hypot(iip_e - zone.east_km, iip_n - zone.north_km)
            if dist <= zone.radius_km:
                return RangeSafetyAssessment(
                    RangeStatus.VIOLATION_FTS_RECOMMENDED,
                    iip_e, iip_n, iip_r,
                    f"IIP intrudes keep-out zone '{zone.name}' ({dist:.1f} km <= {zone.radius_km:.1f} km)",
                )

        if iip_r > self.keep_in_radius_km:
            return RangeSafetyAssessment(
                RangeStatus.VIOLATION_FTS_RECOMMENDED,
                iip_e, iip_n, iip_r,
                f"IIP range {iip_r:.1f} km exceeds {self.keep_in_radius_km:.1f} km keep-in limit",
            )

        if iip_r > (self.keep_in_radius_km - self.caution_margin_km):
            return RangeSafetyAssessment(
                RangeStatus.CAUTION,
                iip_e, iip_n, iip_r,
                f"IIP range {iip_r:.1f} km within {self.caution_margin_km:.1f} km of boundary",
            )

        return RangeSafetyAssessment(RangeStatus.GREEN, iip_e, iip_n, iip_r, "Nominal corridor")

    def mark_terminated(self) -> None:
        self.terminated = True
