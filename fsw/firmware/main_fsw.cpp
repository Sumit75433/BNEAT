#include "../hal/bneat_hal.hpp"
#include "../state_machine.hpp"
#include "attitude_estimator.hpp"
#include "blackbox_logger.hpp"
#include "icm42688p.hpp"
#include "ms5611_baro.hpp"
#include "pyro_controller.hpp"
#include "sx1262_lora.hpp"
#include "telemetry_codec.hpp"
#include "ubx_max_m10s.hpp"

#include <array>
#include <cstdint>

#if defined(BNEAT_HIL_MODE)
  #include <cstdio>
  #include <iostream>
  #include <sstream>
  #include <string>
#endif

namespace {

constexpr std::array<bneat::drivers::PyroChannelCfg, 6> kPyroCfgs{{
    {{1, 0}, 0, 450, 1'500'000U}, // S2_IGN PRI
    {{1, 1}, 1, 450, 1'500'000U}, // S2_IGN BAK
    {{1, 2}, 2, 450, 1'500'000U}, // DROGUE PRI
    {{1, 3}, 3, 450, 1'500'000U}, // DROGUE BAK
    {{1, 4}, 4, 450, 1'500'000U}, // MAIN PRI
    {{1, 5}, 5, 450, 1'500'000U}, // MAIN BAK
}};

bneat::fsw::FlightComputer            g_fc(430.0, 500.0, true);
bneat::drivers::Icm42688P<>           g_imu(0, {0, 10});
bneat::drivers::BaroMS5611<>          g_baro(1, {0, 11});
bneat::drivers::LoraSX1262<>          g_lora(1, {0, 12});
bneat::drivers::UbxMaxM10S            g_gnss;
bneat::firmware::AttitudeEstimator    g_att;
bneat::drivers::PyroBank<>            g_pyro(kPyroCfgs);
bneat::firmware::BlackboxRingBuffer<> g_blackbox;

uint8_t build_flags(const bneat::fsw::FlightTelemetry& tlm, bool gps_fix, bool sensor_fault) noexcept {
    uint8_t f = 0;
    if (tlm.baro_gated)   f |= bneat::comms::FLAG_BARO_GATED;
    if (tlm.s2_ign_cmd)   f |= bneat::comms::FLAG_S2_IGN;
    if (tlm.drogue_fired) f |= bneat::comms::FLAG_DROGUE;
    if (tlm.main_fired)   f |= bneat::comms::FLAG_MAIN;
    if (gps_fix)          f |= bneat::comms::FLAG_GPS_FIX;
    if (tlm.state == bneat::fsw::FlightState::ARMED) f |= bneat::comms::FLAG_ARMED;
    if (sensor_fault)     f |= bneat::comms::FLAG_SENSOR_FAULT;
    return f;
}

void dispatch_pyros(const bneat::fsw::FlightTelemetry& tlm, double tilt_deg) noexcept {
    using bneat::drivers::PyroBank;
    using bneat::drivers::PyroEvent;
    static bool s2_fired = false, drogue_fired = false, main_fired = false;

    if (tlm.s2_ign_cmd && !s2_fired) {
        s2_fired = true;
        (void)g_pyro.fire_event(PyroEvent::S2_IGNITION, PyroBank<>::ARM_MAGIC, static_cast<float>(tilt_deg));
    }
    if (tlm.drogue_fired && !drogue_fired) {
        drogue_fired = true;
        (void)g_pyro.fire_event(PyroEvent::DROGUE, PyroBank<>::ARM_MAGIC);
    }
    if (tlm.main_fired && !main_fired) {
        main_fired = true;
        (void)g_pyro.fire_event(PyroEvent::MAIN, PyroBank<>::ARM_MAGIC);
    }
    if (tlm.state == bneat::fsw::FlightState::LANDED) {
        g_pyro.disarm_all();
    }
    g_pyro.poll();
}

} // namespace

int main() {
    bneat::firmware::Watchdog::init(250U);

#if defined(BNEAT_HIL_MODE)
    // HIL mode: ingest 100 Hz CSV "t_s,accel_z_mps2,pressure_pa,tilt_deg,lat_e7,lon_e7"
    // and emit raw 36-byte BNEAT-TLM v1 binary frames on stdout/UART.
    for (uint8_t ch = 0; ch < 6; ++ch) bneat::hal::PlatformHAL::sitl_adc_mv_[ch] = 1200U;
    g_pyro.arm_all(bneat::drivers::PyroBank<>::ARM_MAGIC, true);
    g_fc.arm(true);

    uint16_t seq = 0;
    uint32_t tick = 0;
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        double t_s = 0.0, az = 0.0, p = 101325.0, tilt = 0.0;
        int32_t lat_e7 = 269124000, lon_e7 = 709120000;
        char c;
        std::istringstream iss(line);
        if (!(iss >> t_s >> c >> az >> c >> p >> c >> tilt >> c >> lat_e7 >> c >> lon_e7)) continue;

        bneat::hal::PlatformHAL::sitl_micros_ = static_cast<uint32_t>(t_s * 1e6);
        const auto tlm = g_fc.step({t_s, az, p, tilt});
        dispatch_pyros(tlm, tilt);

        if ((tick++ % 50U) == 0U) { // 2 Hz telemetry downlink
            bneat::comms::TelemetryFields tf{};
            tf.seq        = seq++;
            tf.mission_ms = static_cast<uint32_t>(t_s * 1000.0);
            tf.state      = static_cast<uint8_t>(tlm.state);
            tf.flags      = build_flags(tlm, true, tlm.baro_stuck);
            tf.alt_m      = static_cast<float>(tlm.alt_m);
            tf.vel_z_mps  = static_cast<float>(tlm.vel_z_mps);
            tf.accel_z_g  = static_cast<float>(tlm.accel_z_g);
            tf.mach       = static_cast<float>(tlm.mach);
            tf.lat_e7     = lat_e7;
            tf.lon_e7     = lon_e7;
            tf.vbat_mv    = 7800U;

            const auto frame = bneat::comms::pack_telemetry(tf);
            g_blackbox.push(frame);
            std::fwrite(frame.data(), 1, frame.size(), stdout);
            std::fflush(stdout);
        }
        bneat::firmware::Watchdog::kick();
    }
    return 0;
#else
    // Embedded MCU flight loop (STM32H7 / Teensy 4.1)
    const bool sensors_ok = g_imu.init() && g_baro.init() && g_lora.init();
    if (sensors_ok && g_pyro.arm_all(bneat::drivers::PyroBank<>::ARM_MAGIC, true)) {
        g_fc.arm(true);
    }

    uint32_t last_tick_us = bneat::hal::PlatformHAL::micros_now();
    uint16_t seq = 0;
    uint32_t loop_cnt = 0;
    float    last_valid_pressure_pa = 101325.0f;
    uint16_t baro_stale_ticks = 0;

    while (true) {
        const uint32_t now_us = bneat::hal::PlatformHAL::micros_now();
        if ((now_us - last_tick_us) < 10'000U) continue; // Strict 100 Hz (10 ms)
        const double dt_s = static_cast<double>(now_us - last_tick_us) * 1e-6;
        last_tick_us = now_us;

        // Drain live GNSS UART bytes into UBX-NAV-PVT parser
        uint8_t gnss_byte = 0;
        for (int n = 0; n < 128 && bneat::hal::PlatformHAL::uart_read_byte(0, gnss_byte); ++n) {
            (void)g_gnss.feed(gnss_byte);
        }

        // IMU read + quaternion attitude + body-to-Earth vertical acceleration rotation
        const auto imu = g_imu.read();
        const bool on_pad = (g_fc.state() == bneat::fsw::FlightState::PAD_IDLE ||
                             g_fc.state() == bneat::fsw::FlightState::ARMED);
        const bool imu_fault = (imu.faults & (bneat::drivers::FAULT_WHOAMI |
                                              bneat::drivers::FAULT_BUS_TIMEOUT |
                                              bneat::drivers::FAULT_STUCK_DATA)) != 0U;
        if (!imu_fault) {
            g_att.update(imu.gyro_dps, imu.accel_g, dt_s, on_pad);
        }
        const double az_mps2  = imu_fault ? 0.0 : g_att.earth_vertical_accel_mps2(imu.accel_g);
        const double tilt_deg = g_att.tilt_deg();

        // Barometer poll with freshness & fault propagation
        const auto baro = g_baro.poll();
        const bool baro_hard_fault = (baro.faults & (bneat::drivers::FAULT_PROM_CRC |
                                                     bneat::drivers::FAULT_BUS_TIMEOUT |
                                                     bneat::drivers::FAULT_STUCK_DATA |
                                                     bneat::drivers::FAULT_OUT_OF_RANGE)) != 0U;
        if (baro.fresh && !baro_hard_fault) {
            last_valid_pressure_pa = baro.pressure_pa;
            baro_stale_ticks = 0;
        } else if (baro_stale_ticks < 60000U) {
            ++baro_stale_ticks;
        }
        const bool baro_unhealthy = baro_hard_fault || (baro_stale_ticks > 10U);
        const double pressure_for_fsw = baro_unhealthy ? 0.0 : static_cast<double>(last_valid_pressure_pa);

        const auto tlm = g_fc.step({static_cast<double>(now_us) * 1e-6, az_mps2, pressure_for_fsw, tilt_deg});
        dispatch_pyros(tlm, tilt_deg);

        if ((loop_cnt++ % 50U) == 0U) {
            const auto& fix = g_gnss.fix();
            bneat::comms::TelemetryFields tf{};
            tf.seq        = seq++;
            tf.mission_ms = now_us / 1000U;
            tf.state      = static_cast<uint8_t>(tlm.state);
            tf.flags      = build_flags(tlm, fix.valid_3d, imu_fault || baro_unhealthy);
            tf.alt_m      = static_cast<float>(tlm.alt_m);
            tf.vel_z_mps  = static_cast<float>(tlm.vel_z_mps);
            tf.accel_z_g  = static_cast<float>(tlm.accel_z_g);
            tf.mach       = static_cast<float>(tlm.mach);
            tf.lat_e7     = fix.lat_e7;
            tf.lon_e7     = fix.lon_e7;
            tf.vbat_mv    = bneat::hal::PlatformHAL::adc_read_mv(6);

            const auto frame = bneat::comms::pack_telemetry(tf);
            g_blackbox.push(frame);
            (void)g_lora.transmit_packet(frame);
        }
        bneat::firmware::Watchdog::kick();
    }
#endif
}
