"""Project BNEAT: 6-DOF Quaternion Rigid-Body Supersonic Flight Dynamics & Fin Flutter Solver."""
from dataclasses import dataclass
import math
from typing import Tuple
import numpy as np
from sim.atmosphere import get_atmosphere, GAMMA


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=float)


def quat_to_dcm(q: np.ndarray) -> np.ndarray:
    """Convert unit quaternion [w, x, y, z] (body-to-ENU) to 3x3 rotation matrix."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
        [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
        [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ], dtype=float)


def euler_to_quat_launch(elev_deg: float, azim_deg: float) -> np.ndarray:
    """Build body-to-ENU quaternion where body +Z points along launch rail (elev from horiz, azim CW from North)."""
    el = math.radians(elev_deg)
    az = math.radians(azim_deg)
    bz = np.array([math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el)])
    up_ref = np.array([0.0, 0.0, 1.0])
    cross = np.cross(up_ref, bz)
    dot = float(np.dot(up_ref, bz))
    norm_c = float(np.linalg.norm(cross))
    if norm_c < 1e-9:
        return np.array([1.0, 0.0, 0.0, 0.0])
    axis = cross / norm_c
    angle = math.acos(max(-1.0, min(1.0, dot)))
    half = 0.5 * angle
    return np.array([math.cos(half), *(axis * math.sin(half))])


@dataclass
class WindModel:
    """Altitude-layered wind profile (surface wind + stratospheric jet stream around 11-14 km)."""
    surface_speed_mps: float = 5.0
    surface_dir_deg: float = 270.0       # Wind blowing FROM direction (meteorological)
    jet_speed_mps: float = 28.0
    jet_dir_deg: float = 260.0
    jet_alt_m: float = 12000.0
    jet_sigma_m: float = 3500.0

    def wind_enu(self, alt_m: float) -> np.ndarray:
        """Return wind velocity vector [vx_E, vy_N, vz_U] in m/s."""
        s_to = math.radians((self.surface_dir_deg + 180.0) % 360.0)
        j_to = math.radians((self.jet_dir_deg + 180.0) % 360.0)

        bl_factor = min(1.0, (max(alt_m, 1.0) / 1000.0) ** 0.25)
        jet_factor = math.exp(-0.5 * ((alt_m - self.jet_alt_m) / self.jet_sigma_m) ** 2)
        strat_decay = math.exp(-max(0.0, alt_m - 22000.0) / 18000.0)

        vx = (self.surface_speed_mps * bl_factor * math.sin(s_to) +
              self.jet_speed_mps * jet_factor * math.sin(j_to)) * strat_decay
        vy = (self.surface_speed_mps * bl_factor * math.cos(s_to) +
              self.jet_speed_mps * jet_factor * math.cos(j_to)) * strat_decay
        return np.array([vx, vy, 0.0])


@dataclass
class FinFlutterSpec:
    """Fin geometry & composite shear modulus for NACA TN 4197 flutter check."""
    root_chord_m: float = 0.22
    tip_chord_m: float = 0.08
    semispan_m: float = 0.090
    thickness_m: float = 0.0065       # 6.5 mm tapered carbon/epoxy (clears >= 1.25x flutter margin)
    shear_modulus_pa: float = 5.5e9   # ±45 deg carbon/epoxy laminate G_E (~5.5 GPa)


def fin_flutter_velocity(spec: FinFlutterSpec, alt_m: float) -> float:
    """Estimate fin flutter critical velocity [m/s] using NACA TN 4197 / Martin formula."""
    atmo = get_atmosphere(alt_m)
    a = atmo.speed_of_sound_mps
    area = 0.5 * (spec.root_chord_m + spec.tip_chord_m) * spec.semispan_m
    ar = (spec.semispan_m ** 2) / area
    lam = spec.tip_chord_m / spec.root_chord_m
    tc = spec.thickness_m / spec.root_chord_m

    denom_pa = (1.337 * (ar ** 3) * atmo.pressure_pa * (lam + 1.0)) / (2.0 * (ar + 2.0) * (tc ** 3))
    return a * math.sqrt(spec.shear_modulus_pa / max(denom_pa, 1.0))


@dataclass
class SixDOFConfig:
    # Stage 1 (Booster)
    s1_dry_kg: float = 8.0
    s1_prop_kg: float = 7.8
    s1_thrust_n: float = 3050.0
    s1_burn_s: float = 5.2
    s1_diam_m: float = 0.115
    s1_length_m: float = 2.45
    # Stage 2 (Sustainer)
    s2_dry_kg: float = 4.6
    s2_prop_kg: float = 5.2
    s2_thrust_n: float = 1850.0
    s2_burn_s: float = 5.8
    s2_diam_m: float = 0.098
    s2_length_m: float = 1.65
    # Mission & Aerodynamics
    coast_before_s2_s: float = 4.5
    launch_alt_m: float = 430.0
    launch_elev_deg: float = 87.0
    launch_azim_deg: float = 90.0        # Launching East
    rail_length_m: float = 6.0
    cd_scale: float = 1.0
    cn_alpha: float = 14.0               # Normal force slope [1/rad]
    static_margin_cal: float = 2.2       # (x_CP - x_CG) in calibers
    damping_coeff: float = 1.8           # Pitch/yaw aero damping scale
    drogue_cd_area_m2: float = 0.28
    main_cd_area_m2: float = 4.2
    main_deploy_agl_m: float = 500.0
    wind: WindModel = None

    def __post_init__(self):
        if self.wind is None:
            self.wind = WindModel()


@dataclass
class SixDOFResult:
    apogee_m: float
    apogee_t: float
    max_mach: float
    max_q_kpa: float
    max_accel_g: float
    max_stagnation_k: float
    s2_ign_tilt_deg: float
    s2_ignited: bool
    landing_east_m: float
    landing_north_m: float
    landing_range_m: float
    min_flutter_margin: float
    flight_time_s: float


def _cd_mach(mach: float, scale: float) -> float:
    if mach < 0.75:
        cd = 0.36
    elif mach < 1.05:
        t = (mach - 0.75) / 0.30
        cd = 0.36 + 0.32 * (t * t * (3 - 2 * t))
    elif mach < 2.2:
        t = (mach - 1.05) / 1.15
        cd = 0.68 - 0.40 * (1 - math.exp(-2.8 * t))
    else:
        cd = max(0.25, 0.28 - 0.015 * (mach - 2.2))
    return cd * scale


def run_six_dof(cfg: SixDOFConfig, fin_spec: FinFlutterSpec = FinFlutterSpec()) -> SixDOFResult:
    """Run 6-DOF quaternion ascent/coast + 3-DOF wind-drifted dual-deploy descent."""
    r = np.array([0.0, 0.0, cfg.launch_alt_m], dtype=float)
    v = np.zeros(3, dtype=float)
    q = euler_to_quat_launch(cfg.launch_elev_deg, cfg.launch_azim_deg)
    omega = np.zeros(3, dtype=float)  # Body rates [p, q, r]

    t = 0.0
    dt = 0.02
    t_s1_end = cfg.s1_burn_s
    t_s2_start = t_s1_end + cfg.coast_before_s2_s
    t_s2_end = t_s2_start + cfg.s2_burn_s

    s2_checked = False
    s2_ignited = False
    s2_ign_tilt_deg = 0.0

    apogee_m = cfg.launch_alt_m
    apogee_t = 0.0
    max_mach = 0.0
    max_q_kpa = 0.0
    max_accel_g = 0.0
    max_stag_k = 288.0
    min_flutter_margin = 99.0
    apogee_reached = False
    main_deployed = False

    def derivs(time_s: float, pos: np.ndarray, vel: np.ndarray, quat: np.ndarray, w_body: np.ndarray):
        atmo = get_atmosphere(pos[2])
        dcm = quat_to_dcm(quat)  # body -> ENU
        wind = cfg.wind.wind_enu(pos[2])
        v_rel_enu = vel - wind
        speed = float(np.linalg.norm(v_rel_enu))
        mach = speed / atmo.speed_of_sound_mps
        q_dyn = 0.5 * atmo.density_kgm3 * speed * speed

        if time_s <= t_s1_end:
            mass = cfg.s1_dry_kg + max(0.0, cfg.s1_prop_kg * (1.0 - time_s / cfg.s1_burn_s)) + cfg.s2_dry_kg + cfg.s2_prop_kg
            thrust = cfg.s1_thrust_n
            diam = cfg.s1_diam_m
            length = cfg.s1_length_m
        elif time_s < t_s2_start:
            mass = cfg.s2_dry_kg + cfg.s2_prop_kg
            thrust = 0.0
            diam = cfg.s2_diam_m
            length = cfg.s2_length_m
        elif s2_ignited and time_s <= t_s2_end:
            frac = (time_s - t_s2_start) / cfg.s2_burn_s
            mass = cfg.s2_dry_kg + max(0.0, cfg.s2_prop_kg * (1.0 - frac))
            thrust = cfg.s2_thrust_n
            diam = cfg.s2_diam_m
            length = cfg.s2_length_m
        else:
            mass = cfg.s2_dry_kg + (0.0 if s2_ignited else cfg.s2_prop_kg)
            thrust = 0.0
            diam = cfg.s2_diam_m
            length = cfg.s2_length_m

        area = math.pi * (diam / 2.0) ** 2
        v_rel_body = dcm.T @ v_rel_enu

        cd = _cd_mach(mach, cfg.cd_scale)
        f_body = np.array([0.0, 0.0, thrust], dtype=float)
        tau_body = np.zeros(3, dtype=float)

        on_rail = np.linalg.norm(pos - np.array([0.0, 0.0, cfg.launch_alt_m])) < cfg.rail_length_m and time_s < 2.0

        if speed > 1.0:
            v_unit_b = v_rel_body / speed
            alpha_x = max(-0.35, min(0.35, v_unit_b[0]))
            alpha_y = max(-0.35, min(0.35, v_unit_b[1]))
            beta = math.sqrt(max(1.0, abs(mach * mach - 1.0))) if mach > 1.25 else 1.0
            cna = cfg.cn_alpha / max(1.0, 0.65 * beta)

            f_drag_b = -q_dyn * area * cd * v_unit_b
            f_norm_b = np.array([-q_dyn * area * cna * alpha_x, -q_dyn * area * cna * alpha_y, 0.0])
            f_body += f_drag_b + f_norm_b

            if not on_rail:
                sm_m = cfg.static_margin_cal * diam
                tau_restore = np.array([sm_m * f_norm_b[1], -sm_m * f_norm_b[0], 0.0])
                c_damp = cfg.damping_coeff * q_dyn * area * (length ** 2) / max(speed, 10.0)
                tau_damp = np.array([-c_damp * w_body[0], -c_damp * w_body[1], -0.05 * c_damp * w_body[2]])
                tau_body = tau_restore + tau_damp

        accel_enu = (dcm @ f_body) / mass + np.array([0.0, 0.0, -atmo.gravity_mps2])
        if on_rail:
            rail_axis = dcm[:, 2]
            accel_enu = max(0.0, float(np.dot(accel_enu, rail_axis))) * rail_axis
            dw = np.zeros(3)
        else:
            i_lat = (1.0 / 12.0) * mass * (length ** 2)
            i_roll = 0.5 * mass * ((diam / 2.0) ** 2)
            I_diag = np.array([i_lat, i_lat, i_roll])
            dw = (tau_body - np.cross(w_body, I_diag * w_body)) / I_diag

        dq = 0.5 * quat_mul(quat, np.array([0.0, w_body[0], w_body[1], w_body[2]]))
        stag_k = atmo.temperature_k * (1.0 + 0.5 * (GAMMA - 1.0) * mach * mach)
        return vel, accel_enu, dq, dw, mach, q_dyn, stag_k, speed

    while t < 300.0 and not apogee_reached:
        if not s2_checked and t >= t_s2_start:
            s2_checked = True
            dcm_now = quat_to_dcm(q)
            cos_tilt = max(-1.0, min(1.0, float(dcm_now[2, 2])))
            s2_ign_tilt_deg = math.degrees(math.acos(cos_tilt))
            s2_ignited = s2_ign_tilt_deg < 20.0

        k1_r, k1_v, k1_q, k1_w, mach, q_dyn, stag_k, speed = derivs(t, r, v, q, omega)

        if r[2] > apogee_m:
            apogee_m = float(r[2])
            apogee_t = t
        max_mach = max(max_mach, mach)
        max_q_kpa = max(max_q_kpa, q_dyn / 1000.0)
        max_accel_g = max(max_accel_g, float(np.linalg.norm(k1_v)) / 9.80665)
        max_stag_k = max(max_stag_k, stag_k)
        if speed > 100.0:
            vf = fin_flutter_velocity(fin_spec, float(r[2]))
            min_flutter_margin = min(min_flutter_margin, vf / speed)

        if t > (t_s2_end if s2_ignited else t_s1_end) and v[2] < 0.0:
            apogee_reached = True
            break

        k2_r, k2_v, k2_q, k2_w, *_ = derivs(t + 0.5*dt, r + 0.5*dt*k1_r, v + 0.5*dt*k1_v, q + 0.5*dt*k1_q, omega + 0.5*dt*k1_w)
        k3_r, k3_v, k3_q, k3_w, *_ = derivs(t + 0.5*dt, r + 0.5*dt*k2_r, v + 0.5*dt*k2_v, q + 0.5*dt*k2_q, omega + 0.5*dt*k2_w)
        k4_r, k4_v, k4_q, k4_w, *_ = derivs(t + dt, r + dt*k3_r, v + dt*k3_v, q + dt*k3_q, omega + dt*k3_w)

        r += (dt / 6.0) * (k1_r + 2*k2_r + 2*k3_r + k4_r)
        v += (dt / 6.0) * (k1_v + 2*k2_v + 2*k3_v + k4_v)
        q += (dt / 6.0) * (k1_q + 2*k2_q + 2*k3_q + k4_q)
        q /= np.linalg.norm(q)
        omega += (dt / 6.0) * (k1_w + 2*k2_w + 2*k3_w + k4_w)
        t += dt

    mass_desc = cfg.s2_dry_kg + (0.0 if s2_ignited else cfg.s2_prop_kg)
    dt_d = 0.2
    while t < 3000.0 and r[2] > cfg.launch_alt_m:
        if not main_deployed and (r[2] - cfg.launch_alt_m) <= cfg.main_deploy_agl_m:
            main_deployed = True
        atmo = get_atmosphere(float(r[2]))
        wind = cfg.wind.wind_enu(float(r[2]))
        cda = cfg.main_cd_area_m2 if main_deployed else cfg.drogue_cd_area_m2
        v_rel = v - wind
        speed = float(np.linalg.norm(v_rel))
        f_drag = -0.5 * atmo.density_kgm3 * speed * cda * v_rel
        a_desc = f_drag / mass_desc + np.array([0.0, 0.0, -atmo.gravity_mps2])
        v += a_desc * dt_d
        r += v * dt_d
        t += dt_d

    landing_range = float(math.hypot(r[0], r[1]))
    return SixDOFResult(
        apogee_m=apogee_m,
        apogee_t=apogee_t,
        max_mach=max_mach,
        max_q_kpa=max_q_kpa,
        max_accel_g=max_accel_g,
        max_stagnation_k=max_stag_k,
        s2_ign_tilt_deg=s2_ign_tilt_deg,
        s2_ignited=s2_ignited,
        landing_east_m=float(r[0]),
        landing_north_m=float(r[1]),
        landing_range_m=landing_range,
        min_flutter_margin=min_flutter_margin,
        flight_time_s=t,
    )


if __name__ == "__main__":
    res = run_six_dof(SixDOFConfig())
    print(f"6-DOF Apogee:       {res.apogee_m/1000:.2f} km ASL (t={res.apogee_t:.1f} s)")
    print(f"Max Mach / Max-Q:   Mach {res.max_mach:.2f} | {res.max_q_kpa:.1f} kPa")
    print(f"S2 Ignition Tilt:   {res.s2_ign_tilt_deg:.2f} deg (Ignited={res.s2_ignited})")
    print(f"Fin Flutter Margin: {res.min_flutter_margin:.2f}x (Safe >= 1.25x)")
    print(f"Landing Point:      E={res.landing_east_m/1000:+.2f} km, N={res.landing_north_m/1000:+.2f} km (Range={res.landing_range_m/1000:.2f} km)")
_body) / mass + np.array([0.0, 0.0, -atmo.gravity_mps2])
        if on_rail:
            # Constrain acceleration along rail axis
            rail_axis = dcm[:, 2]
            accel_enu = max(0.0, float(np.dot(accel_enu, rail_axis))) * rail_axis
            dw = np.zeros(3)
        else:
            # Slender-body inertia tensor
            i_lat = (1.0 / 12.0) * mass * (length ** 2)
            i_roll = 0.5 * mass * ((diam / 2.0) ** 2)
            I_diag = np.array([i_lat, i_lat, i_roll])
            dw = (tau_body - np.cross(w_body, I_diag * w_body)) / I_diag

        dq = 0.5 * quat_mul(quat, np.array([0.0, w_body[0], w_body[1], w_body[2]]))
        stag_k = atmo.temperature_k * (1.0 + 0.5 * (GAMMA - 1.0) * mach * mach)
        return vel, accel_enu, dq, dw, mach, q_dyn, stag_k, speed

    # Ascent + Coast 6-DOF RK4 loop
    while t < 300.0 and not apogee_reached:
        if not s2_checked and t >= t_s2_start:
            s2_checked = True
            dcm_now = quat_to_dcm(q)
            cos_tilt = max(-1.0, min(1.0, float(dcm_now[2, 2])))
            s2_ign_tilt_deg = math.degrees(math.acos(cos_tilt))
            # Hardware/FSW tilt lockout: only ignite Stage 2 if tilt < 20 deg
            s2_ignited = s2_ign_tilt_deg < 20.0

        k1_r, k1_v, k1_q, k1_w, mach, q_dyn, stag_k, speed = derivs(t, r, v, q, omega)

        if r[2] > apogee_m:
            apogee_m = float(r[2])
            apogee_t = t
        max_mach = max(max_mach, mach)
        max_q_kpa = max(max_q_kpa, q_dyn / 1000.0)
        max_accel_g = max(max_accel_g, float(np.linalg.norm(k1_v)) / 9.80665)
        max_stag_k = max(max_stag_k, stag_k)
        if speed > 100.0:
            vf = fin_flutter_velocity(fin_spec, float(r[2]))
            min_flutter_margin = min(min_flutter_margin, vf / speed)

        if t > (t_s2_end if s2_ignited else t_s1_end) and v[2] < 0.0:
            apogee_reached = True
            break

        k2_r, k2_v, k2_q, k2_w, *_ = derivs(t + 0.5*dt, r + 0.5*dt*k1_r, v + 0.5*dt*k1_v, q + 0.5*dt*k1_q, omega + 0.5*dt*k1_w)
        k3_r, k3_v, k3_q, k3_w, *_ = derivs(t + 0.5*dt, r + 0.5*dt*k2_r, v + 0.5*dt*k2_v, q + 0.5*dt*k2_q, omega + 0.5*dt*k2_w)
        k4_r, k4_v, k4_q, k4_w, *_ = derivs(t + dt, r + dt*k3_r, v + dt*k3_v, q + dt*k3_q, omega + dt*k3_w)

        r += (dt / 6.0) * (k1_r + 2*k2_r + 2*k3_r + k4_r)
        v += (dt / 6.0) * (k1_v + 2*k2_v + 2*k3_v + k4_v)
        q += (dt / 6.0) * (k1_q + 2*k2_q + 2*k3_q + k4_q)
        q /= np.linalg.norm(q)
        omega += (dt / 6.0) * (k1_w + 2*k2_w + 2*k3_w + k4_w)
        t += dt

    # 3-DOF wind-drifted dual-deploy parachute descent (fast dt=0.2 s)
    mass_desc = cfg.s2_dry_kg + (0.0 if s2_ignited else cfg.s2_prop_kg)
    dt_d = 0.2
    while t < 3000.0 and r[2] > cfg.launch_alt_m:
        if not main_deployed and (r[2] - cfg.launch_alt_m) <= cfg.main_deploy_agl_m:
            main_deployed = True
        atmo = get_atmosphere(float(r[2]))
        wind = cfg.wind.wind_enu(float(r[2]))
        cda = cfg.main_cd_area_m2 if main_deployed else cfg.drogue_cd_area_m2
        # Parachute rapidly matches horizontal wind + terminal vertical descent
        v_rel = v - wind
        speed = float(np.linalg.norm(v_rel))
        f_drag = -0.5 * atmo.density_kgm3 * speed * cda * v_rel
        a_desc = f_drag / mass_desc + np.array([0.0, 0.0, -atmo.gravity_mps2])
        v += a_desc * dt_d
        r += v * dt_d
        t += dt_d

    landing_range = float(math.hypot(r[0], r[1]))
    return SixDOFResult(
        apogee_m=apogee_m,
        apogee_t=apogee_t,
        max_mach=max_mach,
        max_q_kpa=max_q_kpa,
        max_accel_g=max_accel_g,
        max_stagnation_k=max_stag_k,
        s2_ign_tilt_deg=s2_ign_tilt_deg,
        s2_ignited=s2_ignited,
        landing_east_m=float(r[0]),
        landing_north_m=float(r[1]),
        landing_range_m=landing_range,
        min_flutter_margin=min_flutter_margin,
        flight_time_s=t,
    )


if __name__ == "__main__":
    res = run_six_dof(SixDOFConfig())
    print(f"6-DOF Apogee:       {res.apogee_m/1000:.2f} km ASL (t={res.apogee_t:.1f} s)")
    print(f"Max Mach / Max-Q:   Mach {res.max_mach:.2f} | {res.max_q_kpa:.1f} kPa")
    print(f"S2 Ignition Tilt:   {res.s2_ign_tilt_deg:.2f} deg (Ignited={res.s2_ignited})")
    print(f"Fin Flutter Margin: {res.min_flutter_margin:.2f}x (Safe > 1.25x)")
    print(f"Landing Point:      E={res.landing_east_m/1000:+.2f} km, N={res.landing_north_m/1000:+.2f} km (Range={res.landing_range_m/1000:.2f} km)")
