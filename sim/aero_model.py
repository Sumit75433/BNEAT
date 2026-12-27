"""Project BNEAT Phase 6 — High-Fidelity Supersonic Aerodynamics & Mach-Dependent CP Model."""
from __future__ import annotations

from dataclasses import dataclass
import math
from sim.atmosphere import get_atmosphere


@dataclass(frozen=True)
class AirframeAeroSpec:
    """Geometric specification for Barrowman + supersonic aerodynamic calculations."""
    diameter_m: float = 0.098
    body_length_m: float = 1.65
    nose_length_m: float = 0.42          # Von Karman / tangent ogive nose
    num_fins: int = 4
    fin_root_chord_m: float = 0.22
    fin_tip_chord_m: float = 0.08
    fin_semispan_m: float = 0.090
    fin_sweep_m: float = 0.11            # Leading-edge sweep from root to tip
    fin_thickness_m: float = 0.0065
    fin_x_le_m: float = 1.41             # Distance from nose tip to fin root leading edge
    nozzle_exit_diam_m: float = 0.052
    surface_roughness_m: float = 20e-6   # Painted carbon/epoxy (~20 um)

    @property
    def ref_area_m2(self) -> float:
        return math.pi * (0.5 * self.diameter_m) ** 2

    @property
    def wetted_area_m2(self) -> float:
        fin_planform = 0.5 * (self.fin_root_chord_m + self.fin_tip_chord_m) * self.fin_semispan_m
        cyl_len = max(0.0, self.body_length_m - self.nose_length_m)
        nose_area = 0.78 * math.pi * self.diameter_m * self.nose_length_m
        cyl_area = math.pi * self.diameter_m * cyl_len
        return nose_area + cyl_area + 2.0 * self.num_fins * fin_planform


@dataclass(frozen=True)
class AeroCoefficients:
    cd_total: float
    cd_friction: float
    cd_wave: float
    cd_base: float
    cd_induced: float
    cn_alpha: float          # Normal force slope [1/rad]
    x_cp_m: float            # Center of pressure from nose tip [m]
    static_margin_cal: float # (x_cp - x_cg) / diameter
    cm_q: float              # Pitch/yaw damping coefficient
    cl_p: float              # Roll damping coefficient


def dynamic_viscosity_sutherland(temp_k: float) -> float:
    """Sutherland's law for dry air dynamic viscosity [Pa*s]."""
    t = max(100.0, temp_k)
    return 1.458e-6 * (t ** 1.5) / (t + 110.4)


def compute_aero(
    spec: AirframeAeroSpec,
    mach: float,
    alt_m: float,
    alpha_rad: float,
    x_cg_m: float,
    power_on: bool = False,
) -> AeroCoefficients:
    """Evaluate Mach-, Reynolds-, and AoA-dependent aerodynamics and CP shift."""
    atmo = get_atmosphere(alt_m)
    m = max(0.01, mach)
    speed = m * atmo.speed_of_sound_mps
    mu = dynamic_viscosity_sutherland(atmo.temperature_k)
    re = max(1e4, atmo.density_kgm3 * speed * spec.body_length_m / mu)

    # 1. Compressible turbulent skin-friction drag (roughness-limited + compressibility factor)
    cf_smooth = 0.074 / (re ** 0.2)
    cf_rough = 1.0 / (1.89 + 1.62 * math.log10(spec.body_length_m / max(spec.surface_roughness_m, 1e-7))) ** 2.5
    cf_incomp = max(cf_smooth, cf_rough)
    comp_factor = (1.0 + 0.144 * m * m) ** (-0.65)
    cd_friction = cf_incomp * comp_factor * (spec.wetted_area_m2 / spec.ref_area_m2)

    # 2. Nose & fin transonic/supersonic wave drag (C0-continuous at M=0.80 and M=1.10)
    fineness = spec.nose_length_m / spec.diameter_m
    tc = spec.fin_thickness_m / spec.fin_root_chord_m
    fin_area_ratio = (
        spec.num_fins * 0.5 * (spec.fin_root_chord_m + spec.fin_tip_chord_m) * spec.fin_semispan_m
    ) / spec.ref_area_m2

    def _supersonic_wave_drag(mach_val: float) -> float:
        beta_val = math.sqrt(max(0.20, mach_val * mach_val - 1.0))
        cd_nose_sup = (1.0 / (fineness ** 2)) * (1.2 + 0.6 / beta_val)
        cd_fin_sup = (4.0 * (tc ** 2) / beta_val) * fin_area_ratio
        return cd_nose_sup + cd_fin_sup

    if m < 0.80:
        cd_wave = 0.0
    elif m < 1.10:
        u = (m - 0.80) / 0.30
        s = u * u * (3.0 - 2.0 * u)
        cd_wave = s * _supersonic_wave_drag(1.10)
    else:
        cd_wave = _supersonic_wave_drag(m)

    # 3. Base drag (reduced ~65% when motor exhaust plume fills the base recirculation zone)
    if m < 1.0:
        cd_base_off = 0.12 + 0.13 * (m ** 2)
    else:
        cd_base_off = 0.25 / m
    nozzle_ratio = (spec.nozzle_exit_diam_m / spec.diameter_m) ** 2
    cd_base = cd_base_off * (1.0 - 0.65 * nozzle_ratio) if power_on else cd_base_off

    # 4. Barrowman nose + Mach-dependent fin normal-force slope & CP
    cn_nose = 2.0
    x_cp_nose = 0.466 * spec.nose_length_m  # Tangent ogive centroid

    mid_chord_len = math.hypot(
        spec.fin_semispan_m,
        spec.fin_sweep_m + 0.5 * (spec.fin_tip_chord_m - spec.fin_root_chord_m),
    )
    r_body = 0.5 * spec.diameter_m
    k_fb = 1.0 + r_body / (spec.fin_semispan_m + r_body)  # Fin-body interference factor
    cn_fins_sub = (
        k_fb
        * (4.0 * spec.num_fins * (spec.fin_semispan_m / spec.diameter_m) ** 2)
        / (1.0 + math.sqrt(1.0 + (2.0 * mid_chord_len / (spec.fin_root_chord_m + spec.fin_tip_chord_m)) ** 2))
    )

    # Subsonic -> Supersonic fin lift-slope & chordwise CP shift (C0-continuous at M=0.85 and M=1.25)
    scale_085 = 1.0 / math.sqrt(max(0.25, 1.0 - 0.85 * 0.85))
    scale_125 = max(0.35, min(1.35, (4.0 / math.sqrt(1.25 * 1.25 - 1.0)) / (2.0 * math.pi) * 1.45))

    if m < 0.85:
        mach_scale = 1.0 / math.sqrt(max(0.25, 1.0 - m * m))
        mac_frac = 0.25
    elif m <= 1.25:
        u = (m - 0.85) / 0.40
        mach_scale = scale_085 + (scale_125 - scale_085) * u
        mac_frac = 0.25 + 0.25 * u
    else:
        beta = math.sqrt(m * m - 1.0)
        mach_scale = max(0.35, min(1.35, (4.0 / beta) / (2.0 * math.pi) * 1.45))
        mac_frac = 0.50

    cn_fins = cn_fins_sub * mach_scale
    cr, ct = spec.fin_root_chord_m, spec.fin_tip_chord_m
    mac = (2.0 / 3.0) * (cr + ct - (cr * ct) / (cr + ct))
    x_cp_fin = (
        spec.fin_x_le_m
        + (spec.fin_sweep_m / 3.0) * (cr + 2.0 * ct) / (cr + ct)
        + mac_frac * mac
    )

    cn_alpha = cn_nose + cn_fins
    x_cp_m = (cn_nose * x_cp_nose + cn_fins * x_cp_fin) / cn_alpha
    static_margin_cal = (x_cp_m - x_cg_m) / spec.diameter_m

    # 5. Induced drag from Angle of Attack & aerodynamic damping
    a_clamped = max(-0.35, min(0.35, alpha_rad))
    cd_induced = cn_alpha * (a_clamped ** 2)
    cd_total = cd_friction + cd_wave + cd_base + cd_induced

    l_ref = spec.body_length_m
    cm_q = -2.0 * (
        cn_nose * ((x_cp_nose - x_cg_m) / l_ref) ** 2
        + cn_fins * ((x_cp_fin - x_cg_m) / l_ref) ** 2
    )
    cl_p = -0.35 * cn_fins * ((spec.fin_semispan_m + r_body) / spec.diameter_m) ** 2

    return AeroCoefficients(
        cd_total=cd_total,
        cd_friction=cd_friction,
        cd_wave=cd_wave,
        cd_base=cd_base,
        cd_induced=cd_induced,
        cn_alpha=cn_alpha,
        x_cp_m=x_cp_m,
        static_margin_cal=static_margin_cal,
        cm_q=cm_q,
        cl_p=cl_p,
    )
