"""Project BNEAT Phase 8 — Pre-Flight Mission Planning & Go/No-Go Launch Commit Criteria (LCC)."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List


@dataclass(frozen=True)
class PreFlightInputs:
    surface_wind_mps: float
    jet_wind_mps: float
    vbat_mv: int
    pyro_continuity_ok: bool
    gnss_3d_fix: bool
    lora_margin_db: float
    predicted_p95_range_km: float
    nominal_rail_elev_deg: float = 87.0


@dataclass(frozen=True)
class MissionPlanReport:
    go_for_launch: bool
    recommended_rail_elev_deg: float
    checks: Dict[str, bool]
    no_go_reasons: List[str]


def _is_finite_in_range(val: float, lo: float, hi: float) -> bool:
    return math.isfinite(val) and (lo <= val <= hi)


def evaluate_launch_commit(inp: PreFlightInputs) -> MissionPlanReport:
    """Run automated Go/No-Go Flight Readiness Review (FRR) and rail-angle wind compensation."""
    rail_elev_valid = _is_finite_in_range(inp.nominal_rail_elev_deg, 80.0, 90.0)
    surface_wind_valid = _is_finite_in_range(inp.surface_wind_mps, 0.0, 12.0)

    checks = {
        "surface_wind_ok": surface_wind_valid,
        "jet_wind_ok": _is_finite_in_range(inp.jet_wind_mps, 0.0, 40.0),
        "battery_ok": math.isfinite(inp.vbat_mv) and inp.vbat_mv >= 7600,
        "pyro_continuity_ok": bool(inp.pyro_continuity_ok),
        "gnss_fix_ok": bool(inp.gnss_3d_fix),
        "lora_link_ok": math.isfinite(inp.lora_margin_db) and inp.lora_margin_db >= 15.0,
        "recovery_zone_ok": _is_finite_in_range(inp.predicted_p95_range_km, 0.0, 45.0),  # 5 km buffer inside 50 km zone
        "rail_elevation_ok": rail_elev_valid,
    }
    no_go = [name for name, passed in checks.items() if not passed]

    if rail_elev_valid and math.isfinite(inp.surface_wind_mps) and inp.surface_wind_mps >= 0.0:
        # Weathercocking compensation: steepen rail by 0.15 deg per m/s surface wind above 4 m/s (cap 89.0 deg)
        wind_comp = max(0.0, inp.surface_wind_mps - 4.0) * 0.15
        rec_elev = round(min(89.0, max(84.0, inp.nominal_rail_elev_deg + wind_comp)), 2)
    else:
        rec_elev = math.nan

    return MissionPlanReport(
        go_for_launch=(len(no_go) == 0),
        recommended_rail_elev_deg=rec_elev,
        checks=checks,
        no_go_reasons=no_go,
    )
