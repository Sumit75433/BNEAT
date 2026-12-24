#pragma once
#include "../hal/bneat_hal.hpp"
#include <array>
#include <cmath>
#include <cstdint>

namespace bneat::drivers {

enum SensorFault : uint16_t {
    FAULT_NONE            = 0,
    FAULT_WHOAMI          = 1 << 0,
    FAULT_BUS_TIMEOUT     = 1 << 1,
    FAULT_STUCK_DATA      = 1 << 2,
    FAULT_ACCEL_SATURATED = 1 << 3, // |raw| >= 32700 (~15.97 g on ±16 g scale)
    FAULT_GYRO_SATURATED  = 1 << 4,
    FAULT_OUT_OF_RANGE    = 1 << 5,
    FAULT_PROM_CRC        = 1 << 6,
    FAULT_STRAT_CEILING   = 1 << 7, // P < 5.5 kPa (>20 km ASL baro lockout)
};

struct ImuSample {
    uint32_t timestamp_us{0};
    float accel_g[3]{0.f, 0.f, 0.f};   // Body frame [X, Y, Z] in g
    float gyro_dps[3]{0.f, 0.f, 0.f};  // Body frame [p, q, r] in deg/s
    float temp_c{25.f};
    uint16_t faults{FAULT_NONE};
};

template <typename HAL = bneat::hal::PlatformHAL>
class Icm42688P {
public:
    static constexpr uint8_t REG_DEVICE_CONFIG = 0x11;
    static constexpr uint8_t REG_TEMP_DATA1    = 0x1D; // 14 bytes: Temp(2) + Accel(6) + Gyro(6)
    static constexpr uint8_t REG_PWR_MGMT0     = 0x4E;
    static constexpr uint8_t REG_GYRO_CONFIG0  = 0x4F;
    static constexpr uint8_t REG_ACCEL_CONFIG0 = 0x50;
    static constexpr uint8_t REG_WHO_AM_I      = 0x75;
    static constexpr uint8_t EXPECTED_WHOAMI   = 0x47;

    static constexpr float ACCEL_LSB_PER_G_16G     = 2048.0f;
    static constexpr float GYRO_LSB_PER_DPS_2000   = 16.4f;
    static constexpr int16_t RAIL_THRESHOLD_COUNTS = 32700;
    static constexpr uint8_t MAX_STUCK_SAMPLES     = 8;

    constexpr Icm42688P(uint8_t spi_bus, hal::GpioPin cs) noexcept
        : bus_(spi_bus), cs_(cs) {}

    bool init() noexcept {
        uint8_t id = 0;
        if (read_reg(REG_WHO_AM_I, id) != hal::BusStatus::OK || id != EXPECTED_WHOAMI) {
            return false;
        }
        // ±2000 dps @ 1 kHz (0x06), ±16 g @ 1 kHz (0x06), LN mode accel+gyro (0x0F)
        if (write_reg(REG_GYRO_CONFIG0,  0x06) != hal::BusStatus::OK) return false;
        if (write_reg(REG_ACCEL_CONFIG0, 0x06) != hal::BusStatus::OK) return false;
        if (write_reg(REG_PWR_MGMT0,     0x0F) != hal::BusStatus::OK) return false;
        initialized_ = true;
        return true;
    }

    ImuSample read(const float* aux_high_g_accel = nullptr) noexcept {
        ImuSample out{};
        out.timestamp_us = HAL::micros_now();
        if (!initialized_) {
            out.faults |= FAULT_WHOAMI;
            return out;
        }

        std::array<uint8_t, 15> tx{};
        std::array<uint8_t, 15> rx{};
        tx[0] = static_cast<uint8_t>(REG_TEMP_DATA1 | 0x80U);

        if (HAL::spi_transfer(bus_, cs_, tx, rx, 24'000'000U) != hal::BusStatus::OK) {
            out.faults |= FAULT_BUS_TIMEOUT;
            return out;
        }

        auto be16 = [&](size_t idx) noexcept -> int16_t {
            return static_cast<int16_t>((uint16_t(rx[idx]) << 8) | rx[idx + 1]);
        };

        const int16_t raw_t  = be16(1);
        const int16_t raw_ax = be16(3),  raw_ay = be16(5),  raw_az = be16(7);
        const int16_t raw_gx = be16(9),  raw_gy = be16(11), raw_gz = be16(13);

        // Stuck SPI bus check
        const std::array<int16_t, 6> cur{raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz};
        if (cur == last_raw_) {
            if (++stuck_cnt_ >= MAX_STUCK_SAMPLES) out.faults |= FAULT_STUCK_DATA;
        } else {
            stuck_cnt_ = 0;
            last_raw_ = cur;
        }

        auto hit_rail = [](int16_t v) noexcept {
            return v >= RAIL_THRESHOLD_COUNTS || v <= -RAIL_THRESHOLD_COUNTS;
        };

        if (hit_rail(raw_ax) || hit_rail(raw_ay) || hit_rail(raw_az)) {
            out.faults |= FAULT_ACCEL_SATURATED;
        }
        if (hit_rail(raw_gx) || hit_rail(raw_gy) || hit_rail(raw_gz)) {
            out.faults |= FAULT_GYRO_SATURATED;
        }

        out.temp_c = (static_cast<float>(raw_t) / 132.48f) + 25.0f;
        out.accel_g[0] = static_cast<float>(raw_ax) / ACCEL_LSB_PER_G_16G;
        out.accel_g[1] = static_cast<float>(raw_ay) / ACCEL_LSB_PER_G_16G;
        out.accel_g[2] = static_cast<float>(raw_az) / ACCEL_LSB_PER_G_16G;
        out.gyro_dps[0] = static_cast<float>(raw_gx) / GYRO_LSB_PER_DPS_2000;
        out.gyro_dps[1] = static_cast<float>(raw_gy) / GYRO_LSB_PER_DPS_2000;
        out.gyro_dps[2] = static_cast<float>(raw_gz) / GYRO_LSB_PER_DPS_2000;

        // Seamless high-G auxiliary accel handoff (e.g. ADXL375 ±200 g) during 17–41 g BNEAT boost
        if ((out.faults & FAULT_ACCEL_SATURATED) && aux_high_g_accel != nullptr) {
            out.accel_g[0] = aux_high_g_accel[0];
            out.accel_g[1] = aux_high_g_accel[1];
            out.accel_g[2] = aux_high_g_accel[2];
        }
        return out;
    }

private:
    hal::BusStatus write_reg(uint8_t reg, uint8_t val) noexcept {
        const std::array<uint8_t, 2> tx{static_cast<uint8_t>(reg & 0x7FU), val};
        std::array<uint8_t, 2> rx{};
        return HAL::spi_transfer(bus_, cs_, tx, rx, 10'000'000U);
    }

    hal::BusStatus read_reg(uint8_t reg, uint8_t& val) noexcept {
        const std::array<uint8_t, 2> tx{static_cast<uint8_t>(reg | 0x80U), 0x00U};
        std::array<uint8_t, 2> rx{};
        auto st = HAL::spi_transfer(bus_, cs_, tx, rx, 10'000'000U);
        val = rx[1];
        return st;
    }

    uint8_t bus_;
    hal::GpioPin cs_;
    bool initialized_{false};
    std::array<int16_t, 6> last_raw_{};
    uint8_t stuck_cnt_{0};
};

} // namespace bneat::drivers
