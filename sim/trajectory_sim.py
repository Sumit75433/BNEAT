"""Project BNEAT: RK4 2-DOF Supersonic Two-Stage Trajectory & Recovery Simulator."""
from dataclasses import dataclass, field
import math
from typing import List, Optional
from sim.atmosphere import get_atmosphere, GAMMA


@dataclass
class StageSpec:
    name: str
    dry_mass_kg: float       # Structural + avionics + motor casing mass
    prop_mass_kg: float      # Propellant mass
    avg_thrust_n: float      # Average thrust [N]
    burn_time_s: float       # Burn duration [s]
    diameter_m: float        # Outer airframe diameter [m]
    cd_subsonic: float = 0.36
    cd_transonic_peak: float = 0.68
    cd_supersonic_min: float = 0.28

    @property
    def ref_area_m2(self) -> float:
        return math.pi * (self.diameter_m / 2.0) ** 2

    @property
    def mass_flow_kgps(self) -> float:
        return self.prop_mass_kg / self.burn_time_s

    def drag_coeff(self, mach: float) -> float:
        """Smooth Mach-dependent Cd curve with transonic wave drag peak at M=1.05."""
        if mach < 0.75:
            return self.cd_subsonic
        if mach < 1.05:
            t = (mach - 0.75) / 0.30
            return self.cd_subsonic + (self.cd_transonic_peak - self.cd_subsonic) * (t * t * (3 - 2 * t))
        if mach < 2.2:
            t = (mach - 1.05) / 1.15
            return self.cd_transonic_peak - (self.cd_transonic_peak - self.cd_supersonic_min) * (1 - math.exp(-2.8 * t))
        return max(self.cd_supersonic_min * 0.90, self.cd_supersonic_min - 0.015 * (mach - 2.2))


@dataclass
class MissionConfig:
    stage1: StageSpec
    stage2: Optional[StageSpec] = None
    coast_before_s2_s: float = 3.5
    launch_alt_m: float = 430.0          # Launch site elevation ASL [m]
    launch_angle_deg: float = 87.0       # Elevation from horizontal (87 deg = 3 deg tilt)
    drogue_cd_area_m2: float = 0.28      # Drogue Cd * A [m^2]
    main_cd_area_m2: float = 4.2         # Main chute Cd * A [m^2]
    main_deploy_agl_m: float = 500.0
    dt_s: float = 0.01                   # 100 Hz simulation step


@dataclass
class SimStep:
    t: float
    x: float
    z: float
    vx: float
    vz: float
    ax: float
    az: float
    mass: float
    mach: float
    q_pa: float
    stagnation_k: float
    phase: str


@dataclass
class SimResult:
    steps: List[SimStep] = field(default_factory=list)
    apogee_m: float = 0.0
    apogee_t: float = 0.0
    max_mach: float = 0.0
    max_q_kpa: float = 0.0
    max_accel_g: float = 0.0
    max_stagnation_k: float = 0.0
    landing_x_m: float = 0.0
    flight_time_s: float = 0.0


def default_bneat_config() -> MissionConfig:
    """Baseline two-stage BNEAT-1 vehicle sized to clear >30 km ASL (~35 km nominal)."""
    s1 = StageSpec(
        name="BNEAT-S1-Booster",
        dry_mass_kg=8.0,
        prop_mass_kg=7.8,
        avg_thrust_n=3050.0,
        burn_time_s=5.2,
        diameter_m=0.115,
    )
    s2 = StageSpec(
        name="BNEAT-S2-Sustainer",
        dry_mass_kg=4.6,
        prop_mass_kg=5.2,
        avg_thrust_n=1850.0,
        burn_time_s=5.8,
        diameter_m=0.098,
    )
    return MissionConfig(stage1=s1, stage2=s2, coast_before_s2_s=4.5)


def run_simulation(cfg: MissionConfig) -> SimResult:
    """Run RK4 2-DOF trajectory from liftoff through dual-deploy touchdown."""
    dt = cfg.dt_s
    t = 0.0
    x = 0.0
    z = cfg.launch_alt_m
    vx = 0.0
    vz = 0.0
    theta0 = math.radians(cfg.launch_angle_deg)

    s1 = cfg.stage1
    s2 = cfg.stage2
    t_s1_end = s1.burn_time_s
    t_s2_start = t_s1_end + cfg.coast_before_s2_s if s2 else 1e9
    t_s2_end = t_s2_start + (s2.burn_time_s if s2 else 0.0)

    apogee_reached = False
    main_deployed = False
    res = SimResult()

    def state_params(time_s: float, pos_z: float, vel_x: float, vel_z: float):
        atmo = get_atmosphere(pos_z)
        speed = math.hypot(vel_x, vel_z)
        mach = speed / atmo.speed_of_sound_mps
        q = 0.5 * atmo.density_kgm3 * speed * speed

        if time_s <= t_s1_end:
            phase = "BOOST_S1"
            m_s2 = (s2.dry_mass_kg + s2.prop_mass_kg) if s2 else 0.0
            mass = s1.dry_mass_kg + max(0.0, s1.prop_mass_kg - s1.mass_flow_kgps * time_s) + m_s2
            thrust = s1.avg_thrust_n
            drag = q * s1.ref_area_m2 * s1.drag_coeff(mach)
        elif s2 and time_s < t_s2_start:
            phase = "COAST_S1"
            mass = s2.dry_mass_kg + s2.prop_mass_kg
            thrust = 0.0
            drag = q * s2.ref_area_m2 * s2.drag_coeff(mach)
        elif s2 and time_s <= t_s2_end:
            phase = "BOOST_S2"
            dt_s2 = time_s - t_s2_start
            mass = s2.dry_mass_kg + max(0.0, s2.prop_mass_kg - s2.mass_flow_kgps * dt_s2)
            thrust = s2.avg_thrust_n
            drag = q * s2.ref_area_m2 * s2.drag_coeff(mach)
        else:
            active = s2 if s2 else s1
            mass = active.dry_mass_kg
            thrust = 0.0
            if not apogee_reached:
                phase = "COAST"
                drag = q * active.ref_area_m2 * active.drag_coeff(mach)
            elif not main_deployed:
                phase = "DROGUE_DESCENT"
                drag = q * cfg.drogue_cd_area_m2
            else:
                phase = "MAIN_DESCENT"
                drag = q * cfg.main_cd_area_m2

        if speed > 0.5:
            ux, uz = vel_x / speed, vel_z / speed
        else:
            ux, uz = math.cos(theta0), math.sin(theta0)

        ax = (thrust - drag) * ux / mass
        az = (thrust - drag) * uz / mass - atmo.gravity_mps2
        stag_k = atmo.temperature_k * (1.0 + 0.5 * (GAMMA - 1.0) * mach * mach)
        return ax, az, mass, mach, q, stag_k, phase

    max_time = 2400.0
    while t < max_time:
        ax1, az1, mass, mach, q, stag_k, phase = state_params(t, z, vx, vz)

        res.steps.append(SimStep(t, x, z, vx, vz, ax1, az1, mass, mach, q, stag_k, phase))
        if z > res.apogee_m:
            res.apogee_m = z
            res.apogee_t = t
        res.max_mach = max(res.max_mach, mach)
        res.max_q_kpa = max(res.max_q_kpa, q / 1000.0)
        res.max_accel_g = max(res.max_accel_g, math.hypot(ax1, az1) / 9.80665)
        res.max_stagnation_k = max(res.max_stagnation_k, stag_k)

        if t > t_s2_end and not apogee_reached and vz < 0.0:
            apogee_reached = True
        if apogee_reached and not main_deployed and (z - cfg.launch_alt_m) <= cfg.main_deploy_agl_m:
            main_deployed = True

        k1_x, k1_z, k1_vx, k1_vz = vx, vz, ax1, az1
        ax2, az2, *_ = state_params(t + 0.5 * dt, z + 0.5 * dt * k1_z, vx + 0.5 * dt * k1_vx, vz + 0.5 * dt * k1_vz)
        k2_x, k2_z, k2_vx, k2_vz = vx + 0.5 * dt * k1_vx, vz + 0.5 * dt * k1_vz, ax2, az2
        ax3, az3, *_ = state_params(t + 0.5 * dt, z + 0.5 * dt * k2_z, vx + 0.5 * dt * k2_vx, vz + 0.5 * dt * k2_vz)
        k3_x, k3_z, k3_vx, k3_vz = vx + 0.5 * dt * k2_vx, vz + 0.5 * dt * k2_vz, ax3, az3
        ax4, az4, *_ = state_params(t + dt, z + dt * k3_z, vx + dt * k3_vx, vz + dt * k3_vz)
        k4_x, k4_z, k4_vx, k4_vz = vx + dt * k3_vx, vz + dt * k3_vz, ax4, az4

        x += (dt / 6.0) * (k1_x + 2 * k2_x + 2 * k3_x + k4_x)
        z += (dt / 6.0) * (k1_z + 2 * k2_z + 2 * k3_z + k4_z)
        vx += (dt / 6.0) * (k1_vx + 2 * k2_vx + 2 * k3_vx + k4_vx)
        vz += (dt / 6.0) * (k1_vz + 2 * k2_vz + 2 * k3_vz + k4_vz)
        t += dt

        if apogee_reached and z <= cfg.launch_alt_m:
            res.landing_x_m = x
            res.flight_time_s = t
            break

    return res


if __name__ == "__main__":
    result = run_simulation(default_bneat_config())
    print(f"Apogee:            {result.apogee_m / 1000.0:.2f} km ASL (t={result.apogee_t:.1f} s)")
    print(f"Max Mach:          {result.max_mach:.2f}")
    print(f"Max-Q:             {result.max_q_kpa:.1f} kPa")
    print(f"Max Accel:         {result.max_accel_g:.1f} g")
    print(f"Peak Stagnation T: {result.max_stagnation_k:.0f} K ({result.max_stagnation_k - 273.15:.0f} C)")
    print(f"Downrange Drift:   {result.landing_x_m / 1000.0:.2f} km")
    print(f"Total Flight Time: {result.flight_time_s:.1f} s")
