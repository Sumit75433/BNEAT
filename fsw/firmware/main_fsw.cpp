#include "../hal/bneat_hal.hpp"
#include "../state_machine.hpp"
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
bneat::drivers::PyroBank<>            g_pyro(kPyroCfgs);
bneat::firmware::BlackboxRingBuffer<> g_blackbox;

uint8_t build_flags(const bneat::fsw::FlightTelemetry& tlm, bool gps_fix) noexcept {
    uint8_t f = 0;
    if (tlm.baro_gated)   f |= bneat::comms::FLAG_BARO_GATED;
    if (tlm.s2_ign_cmd)   f |= bneat::comms::FLAG_S2_IGN;
    if (tlm.drogue_fired) f |= bneat::comms::FLAG_DROGUE;
    if (tlm.main_fired)   f |= bneat::comms::FLAG_MAIN;
    if (gps_fix)          f |= bneat::comms::FLAG_GPS_FIX;
    if (tlm.state == bneat::fsw::FlightState::ARMED) f |= bneat::comms::FLAG_ARMED;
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
            tf.flags      = build_flags(tlm, true);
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

    while (true) {
        const uint32_t now_us = bneat::hal::PlatformHAL::micros_now();
        if ((now_us - last_tick_us) < 10'000U) continue; // Strict 100 Hz (10 ms)
        last_tick_us = now_us;

        const auto imu  = g_imu.read();
        const auto baro = g_baro.poll();
        const double az_mps2 = (static_cast<double>(imu.accel_g[2]) - 1.0) * 9.80665;
        const auto tlm = g_fc.step({static_cast<double>(now_us) * 1e-6, az_mps2, baro.pressure_pa, 0.0});

        dispatch_pyros(tlm, 0.0);

        if ((loop_cnt++ % 50U) == 0U) {
            const auto& fix = g_gnss.fix();
            bneat::comms::TelemetryFields tf{};
            tf.seq        = seq++;
            tf.mission_ms = now_us / 1000U;
            tf.state      = static_cast<uint8_t>(tlm.state);
            tf.flags      = build_flags(tlm, fix.valid_3d);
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
