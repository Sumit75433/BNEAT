#pragma once
#include "../hal/bneat_hal.hpp"
#include "icm42688p.hpp"
#include <array>
#include <cstdint>

namespace bneat::drivers {

struct BaroSample {
    uint32_t timestamp_us{0};
    float pressure_pa{101325.f};
    float temp_c{20.f};
    bool fresh{false};
    uint16_t faults{FAULT_NONE};
};

template <typename HAL = bneat::hal::PlatformHAL>
class BaroMS5611 {
public:
    static constexpr uint8_t CMD_RESET      = 0x1E;
    static constexpr uint8_t CMD_CONV_D1    = 0x48; // OSR=4096 (9.04 ms max)
    static constexpr uint8_t CMD_CONV_D2    = 0x58; // OSR=4096 (9.04 ms max)
    static constexpr uint8_t CMD_ADC_READ   = 0x00;
    static constexpr uint8_t CMD_PROM_BASE  = 0xA0;
    static constexpr uint32_t CONV_TIME_US  = 9200U;
    static constexpr float STRAT_GATE_PA    = 5500.0f; // BNEAT ICD: hard-gate >20 km ASL
    static constexpr uint8_t MAX_STUCK_READ = 6;

    constexpr BaroMS5611(uint8_t spi_bus, hal::GpioPin cs) noexcept
        : bus_(spi_bus), cs_(cs) {}

    bool init() noexcept {
        send_cmd(CMD_RESET);
        // Read 8 x 16-bit factory PROM words and verify AN520 CRC-4
        for (uint8_t i = 0; i < 8; ++i) {
            const std::array<uint8_t, 3> tx{static_cast<uint8_t>(CMD_PROM_BASE + (i << 1)), 0, 0};
            std::array<uint8_t, 3> rx{};
            if (HAL::spi_transfer(bus_, cs_, tx, rx, 10'000'000U) != hal::BusStatus::OK) return false;
            prom_[i] = static_cast<uint16_t>((uint16_t(rx[1]) << 8) | rx[2]);
        }
        if (!verify_crc4(prom_)) return false;
        initialized_ = true;
        start_conversion(Phase::WAIT_D1);
        return true;
    }

    // Non-blocking poll called inside the 100 Hz FSW loop (10 ms > 9.2 ms OSR-4096)
    BaroSample poll() noexcept {
        BaroSample out = last_sample_;
        out.fresh = false;
        if (!initialized_) {
            out.faults |= FAULT_PROM_CRC;
            return out;
        }
        const uint32_t now = HAL::micros_now();
        if ((now - conv_start_us_) < CONV_TIME_US) return out;

        uint32_t adc = 0;
        if (read_adc24(adc) != hal::BusStatus::OK) {
            out.faults |= FAULT_BUS_TIMEOUT;
            return out;
        }

        if (phase_ == Phase::WAIT_D1) {
            d1_ = adc;
            start_conversion(Phase::WAIT_D2);
            return out;
        }

        d2_ = adc;
        start_conversion(Phase::WAIT_D1);

        // Stuck-register detection
        if (d1_ == last_d1_ && d2_ == last_d2_) {
            if (++stuck_cnt_ >= MAX_STUCK_READ) out.faults |= FAULT_STUCK_DATA;
        } else {
            stuck_cnt_ = 0;
            last_d1_ = d1_;
            last_d2_ = d2_;
        }

        // MS5611 1st + 2nd-order temperature compensation (essential at -56 C tropopause)
        const int64_t dT = static_cast<int64_t>(d2_) - (static_cast<int64_t>(prom_[5]) << 8);
        int64_t temp = 2000 + ((dT * static_cast<int64_t>(prom_[6])) >> 23);
        int64_t off  = (static_cast<int64_t>(prom_[2]) << 16) + ((static_cast<int64_t>(prom_[4]) * dT) >> 7);
        int64_t sens = (static_cast<int64_t>(prom_[1]) << 15) + ((static_cast<int64_t>(prom_[3]) * dT) >> 8);

        if (temp < 2000) {
            const int64_t t_low = temp - 2000;
            int64_t t2    = (dT * dT) >> 31;
            int64_t off2  = (5 * t_low * t_low) >> 1;
            int64_t sens2 = (5 * t_low * t_low) >> 2;
            if (temp < -1500) {
                const int64_t t_vlow = temp + 1500;
                off2  += 7 * t_vlow * t_vlow;
                sens2 += (11 * t_vlow * t_vlow) >> 1;
            }
            temp -= t2;
            off  -= off2;
            sens -= sens2;
        }

        const int64_t p_mbar_x100 = (((static_cast<int64_t>(d1_) * sens) >> 21) - off) >> 15;
        out.timestamp_us = now;
        out.pressure_pa  = static_cast<float>(p_mbar_x100); // 0.01 mbar == 1.0 Pa
        out.temp_c       = static_cast<float>(temp) * 0.01f;
        out.fresh        = true;
        out.faults       = (stuck_cnt_ >= MAX_STUCK_READ) ? FAULT_STUCK_DATA : FAULT_NONE;

        if (out.pressure_pa < 500.f || out.pressure_pa > 120000.f) out.faults |= FAULT_OUT_OF_RANGE;
        if (out.pressure_pa < STRAT_GATE_PA)                       out.faults |= FAULT_STRAT_CEILING;

        last_sample_ = out;
        return out;
    }

    static bool verify_crc4(std::array<uint16_t, 8> p) noexcept {
        const uint16_t expected = p[7] & 0x000FU;
        p[7] &= 0xFF00U;
        uint16_t n_rem = 0;
        for (int cnt = 0; cnt < 16; ++cnt) {
            n_rem ^= (cnt & 1) ? (p[cnt >> 1] & 0x00FFU) : (p[cnt >> 1] >> 8);
            for (int bit = 8; bit > 0; --bit) {
                n_rem = (n_rem & 0x8000U) ? static_cast<uint16_t>((n_rem << 1) ^ 0x3000U)
                                          : static_cast<uint16_t>(n_rem << 1);
            }
        }
        return ((n_rem >> 12) & 0x000FU) == expected;
    }

private:
    enum class Phase : uint8_t { WAIT_D1, WAIT_D2 };

    void send_cmd(uint8_t cmd) noexcept {
        const std::array<uint8_t, 1> tx{cmd};
        std::array<uint8_t, 1> rx{};
        (void)HAL::spi_transfer(bus_, cs_, tx, rx, 10'000'000U);
    }

    void start_conversion(Phase next) noexcept {
        phase_ = next;
        conv_start_us_ = HAL::micros_now();
        send_cmd(next == Phase::WAIT_D1 ? CMD_CONV_D1 : CMD_CONV_D2);
    }

    hal::BusStatus read_adc24(uint32_t& out) noexcept {
        const std::array<uint8_t, 4> tx{CMD_ADC_READ, 0, 0, 0};
        std::array<uint8_t, 4> rx{};
        auto st = HAL::spi_transfer(bus_, cs_, tx, rx, 10'000'000U);
        out = (uint32_t(rx[1]) << 16) | (uint32_t(rx[2]) << 8) | rx[3];
        return st;
    }

    uint8_t bus_;
    hal::GpioPin cs_;
    bool initialized_{false};
    std::array<uint16_t, 8> prom_{};
    Phase phase_{Phase::WAIT_D1};
    uint32_t conv_start_us_{0};
    uint32_t d1_{0}, d2_{0}, last_d1_{0}, last_d2_{0};
    uint8_t stuck_cnt_{0};
    BaroSample last_sample_{};
};

} // namespace bneat::drivers
