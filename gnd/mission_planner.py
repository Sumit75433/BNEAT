"""Project BNEAT Phase 8 — Pre-Flight Mission Planning & Go/No-Go Launch Commit Criteria (LCC)."""
from __future__ import annotations

from dataclasses import dataclass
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


def evaluate_launch_commit(inp: PreFlightInputs) -> MissionPlanReport:
    """Run automated Go/No-Go Flight Readiness Review (FRR) and rail-angle wind compensation."""
    checks = {
        "surface_wind_ok": inp.surface_wind_mps <= 12.0,
        "jet_wind_ok": inp.jet_wind_mps <= 40.0,
        "battery_ok": inp.vbat_mv >= 7600,
        "pyro_continuity_ok": inp.pyro_continuity_ok,
        "gnss_fix_ok": inp.gnss_3d_fix,
        "lora_link_ok": inp.lora_margin_db >= 15.0,
        "recovery_zone_ok": inp.predicted_p95_range_km <= 45.0,  # 5 km safety buffer inside 50 km zone
    }
    no_go = [name for name, passed in checks.items() if not passed]

    # Weathercocking compensation: steepen rail by 0.15 deg per m/s surface wind above 4 m/s (cap 89.0 deg)
    wind_comp = max(0.0, inp.surface_wind_mps - 4.0) * 0.15
    rec_elev = min(89.0, max(84.0, inp.nominal_rail_elev_deg + wind_comp))

    return MissionPlanReport(
        go_for_launch=(len(no_go) == 0),
        recommended_rail_elev_deg=round(rec_elev, 2),
        checks=checks,
        no_go_reasons=no_go,
    )
