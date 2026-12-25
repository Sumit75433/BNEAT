"""Project BNEAT: End-to-End Software-in-the-Loop (SITL) Verification Harness."""
import random
from sim.atmosphere import get_atmosphere
from sim.trajectory_sim import default_bneat_config, run_simulation
from fsw.flight_computer import FlightComputer, FlightState, SensorSample
from comms.telemetry import TelemetryPacket, lora_link_budget


def run_sitl() -> None:
    rng = random.Random(42)
    cfg = default_bneat_config()
    sim = run_simulation(cfg)

    fc = FlightComputer(
        ground_alt_m=cfg.launch_alt_m,
        main_deploy_agl_m=cfg.main_deploy_agl_m,
        two_stage=(cfg.stage2 is not None),
    )
    assert fc.arm(continuity_ok=True)
    prev_state = fc.state
    transitions = []
    drogue_t = None
    main_t = None
    packets_ok = 0

    for idx, s in enumerate(sim.steps):
        atmo = get_atmosphere(s.z)
        noisy_az = s.az + rng.gauss(0.0, 0.15)
        baro_p = atmo.pressure_pa + rng.gauss(0.0, 12.0)
        if 0.85 <= s.mach <= 1.20:
            baro_p += 1800.0  # Simulated transonic shock spike
        baro_p = max(baro_p, 2500.0)  # Simulated MEMS barometer ceiling (~25 km)

        tlm = fc.step(SensorSample(t_s=s.t, accel_z_mps2=noisy_az, pressure_pa=baro_p))

        if tlm.state != prev_state:
            transitions.append((s.t, prev_state.name, tlm.state.name, s.z / 1000.0))
            if tlm.state == FlightState.APOGEE:
                drogue_t = s.t
            if tlm.state == FlightState.MAIN_DESCENT:
                main_t = s.t
            prev_state = tlm.state

        if idx % 10 == 0:
            flags = (
                (int(tlm.baro_gated) << 0) | (int(tlm.s2_ign_cmd) << 1)
                | (int(tlm.drogue_fired) << 2) | (int(tlm.main_fired) << 3)
            pkt = TelemetryPacket(
                seq=packets_ok,
                mission_ms=int(s.t * 1000),
                state=int(tlm.state),
                flags=flags,
                alt_m=tlm.alt_m,
                vel_z_mps=tlm.vel_z_mps,
                accel_z_g=tlm.accel_z_g,
                mach=tlm.mach,
                lat_deg=26.9124,
                lon_deg=75.7873,
                vbat_mv=8150,
            )
            decoded = TelemetryPacket.unpack(pkt.pack())
            assert decoded.seq == pkt.seq and decoded.state == pkt.state
            packets_ok += 1

    link = lora_link_budget(slant_range_km=45.0, freq_mhz=866.0)

    print("=== PROJECT BNEAT SITL VERIFICATION REPORT ===")
    print(f"Truth Apogee:      {sim.apogee_m / 1000.0:.2f} km ASL at t={sim.apogee_t:.2f} s")
    print(f"Max Mach / Max-Q:  Mach {sim.max_mach:.2f} | {sim.max_q_kpa:.1f} kPa")
    print(f"Max Accel / StagT: {sim.max_accel_g:.1f} g | {sim.max_stagnation_k:.0f} K")
    print(f"Drogue Fired At:   t={drogue_t:.2f} s (err vs truth apogee: {drogue_t - sim.apogee_t:+.2f} s)" if drogue_t else "Drogue: NOT FIRED")
    print(f"Main Fired At:     t={main_t:.2f} s" if main_t else "Main: NOT FIRED")
    print(f"Downrange Drift:   {sim.landing_x_m / 1000.0:.2f} km | Total Time: {sim.flight_time_s:.1f} s")
    print(f"Telemetry Frames:  {packets_ok} packed & CRC-16 verified (0 errors)")
    print(f"LoRa 45 km Link:   RX={link['rx_power_dbm']} dBm | Margin={link['fade_margin_db']} dB (OK={link['link_ok']})")
    print("State Transitions:")
    for t_s, old_s, new_s, alt_km in transitions:
        print(f"  t={t_s:6.2f}s | {old_s:14s} -> {new_s:14s} | truth_alt={alt_km:5.2f} km")

    assert sim.apogee_m > 30000.0, f"Apogee below 30 km target: {sim.apogee_m:.1f} m"
    assert drogue_t is not None and abs(drogue_t - sim.apogee_t) < 2.5, "Apogee detection out of tolerance!"
    assert main_t is not None, "Main chute never deployed!"
    assert link["link_ok"], "LoRa link margin insufficient!"
    print("ALL SITL ASSERTIONS PASSED.")


if __name__ == "__main__":
    run_sitl()
