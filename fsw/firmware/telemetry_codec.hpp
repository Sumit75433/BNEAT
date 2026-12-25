#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace bneat::comms {

constexpr uint16_t SYNC_WORD   = 0xB4EA;
constexpr size_t   PACKET_SIZE = 36;

enum TlmFlags : uint8_t {
    FLAG_BARO_GATED   = 1U << 0,
    FLAG_S2_IGN       = 1U << 1,
    FLAG_DROGUE       = 1U << 2,
    FLAG_MAIN         = 1U << 3,
    FLAG_GPS_FIX      = 1U << 4,
    FLAG_ARMED        = 1U << 5,
    FLAG_SENSOR_FAULT = 1U << 6,
};

struct TelemetryFields {
    uint16_t seq{0};
    uint32_t mission_ms{0};
    uint8_t  state{0};
    uint8_t  flags{0};
    float    alt_m{0.0f};
    float    vel_z_mps{0.0f};
    float    accel_z_g{0.0f};
    float    mach{0.0f};
    int32_t  lat_e7{0};
    int32_t  lon_e7{0};
    uint16_t vbat_mv{0};
};

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) noexcept {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000U)
                ? static_cast<uint16_t>((crc << 1) ^ 0x1021U)
                : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

inline std::array<uint8_t, PACKET_SIZE> pack_telemetry(const TelemetryFields& f) noexcept {
    std::array<uint8_t, PACKET_SIZE> buf{};
    auto put = [&](size_t off, auto val) noexcept {
        std::memcpy(buf.data() + off, &val, sizeof(val));
    };

    const int32_t m_scaled = static_cast<int32_t>(std::lround(f.mach * 100.0f));
    const int16_t mach_x100 = static_cast<int16_t>(
        m_scaled < -32768 ? -32768 : (m_scaled > 32767 ? 32767 : m_scaled)
    );

    put(0,  SYNC_WORD);
    put(2,  f.seq);
    put(4,  f.mission_ms);
    put(8,  f.state);
    put(9,  f.flags);
    put(10, f.alt_m);
    put(14, f.vel_z_mps);
    put(18, f.accel_z_g);
    put(22, mach_x100);
    put(24, f.lat_e7);
    put(28, f.lon_e7);
    put(32, f.vbat_mv);

    const uint16_t crc = crc16_ccitt(buf.data(), 34);
    put(34, crc);
    return buf;
}

} // namespace bneat::comms
