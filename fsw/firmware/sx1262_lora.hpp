#pragma once
#include "../hal/bneat_hal.hpp"
#include "telemetry_codec.hpp"
#include <array>
#include <cstdint>

namespace bneat::drivers {

template <typename HAL = bneat::hal::PlatformHAL>
class LoraSX1262 {
public:
    static constexpr uint8_t CMD_SET_STANDBY       = 0x80;
    static constexpr uint8_t CMD_SET_PACKET_TYPE   = 0x8A;
    static constexpr uint8_t CMD_SET_RF_FREQUENCY  = 0x86;
    static constexpr uint8_t CMD_SET_PA_CONFIG     = 0x95;
    static constexpr uint8_t CMD_SET_TX_PARAMS     = 0x8E;
    static constexpr uint8_t CMD_SET_MOD_PARAMS    = 0x8B;
    static constexpr uint8_t CMD_SET_PKT_PARAMS    = 0x8C;
    static constexpr uint8_t CMD_WRITE_BUFFER      = 0x0E;
    static constexpr uint8_t CMD_SET_TX            = 0x83;
    static constexpr uint32_t FREQ_866MHZ_REG      = 0x36200000U; // 866e6 * 2^25 / 32e6

    constexpr LoraSX1262(uint8_t spi_bus, hal::GpioPin cs) noexcept
        : bus_(spi_bus), cs_(cs) {}

    bool init() noexcept {
        // Standby RC -> LoRa mode -> 866 MHz -> +22 dBm PA -> SF10 / BW125 / CR4_5 -> 36B payload
        if (!cmd2(CMD_SET_STANDBY, 0x00)) return false;
        if (!cmd2(CMD_SET_PACKET_TYPE, 0x01)) return false;

        const std::array<uint8_t, 5> rf{
            CMD_SET_RF_FREQUENCY,
            static_cast<uint8_t>((FREQ_866MHZ_REG >> 24) & 0xFFU),
            static_cast<uint8_t>((FREQ_866MHZ_REG >> 16) & 0xFFU),
            static_cast<uint8_t>((FREQ_866MHZ_REG >> 8)  & 0xFFU),
            static_cast<uint8_t>(FREQ_866MHZ_REG & 0xFFU),
        };
        if (!send_raw(rf)) return false;

        // +22 dBm SX1262 PA config: paDutyCycle=0x04, hpMax=0x07, deviceSel=0x00, paLut=0x01
        if (!send_raw(std::array<uint8_t, 5>{CMD_SET_PA_CONFIG, 0x04, 0x07, 0x00, 0x01})) return false;
        if (!send_raw(std::array<uint8_t, 3>{CMD_SET_TX_PARAMS, 22, 0x04})) return false;
        // SF10 (0x0A), BW 125 kHz (0x04), CR 4/5 (0x01), LowDataRateOpt=0
        if (!send_raw(std::array<uint8_t, 5>{CMD_SET_MOD_PARAMS, 0x0A, 0x04, 0x01, 0x00})) return false;
        // Preamble=8, explicit header, 36-byte payload, CRC on, standard IQ
        if (!send_raw(std::array<uint8_t, 7>{CMD_SET_PKT_PARAMS, 0x00, 0x08, 0x00, 36, 0x01, 0x00})) return false;

        initialized_ = true;
        return true;
    }

    bool transmit_packet(const std::array<uint8_t, comms::PACKET_SIZE>& pkt) noexcept {
        if (!initialized_) return false;
        std::array<uint8_t, 2 + comms::PACKET_SIZE> tx{};
        std::array<uint8_t, 2 + comms::PACKET_SIZE> rx{};
        tx[0] = CMD_WRITE_BUFFER;
        tx[1] = 0x00; // Buffer offset 0
        for (size_t i = 0; i < comms::PACKET_SIZE; ++i) tx[2 + i] = pkt[i];

        if (HAL::spi_transfer(bus_, cs_, tx, rx, 8'000'000U) != hal::BusStatus::OK) return false;
        // Trigger TX (timeout = 0 -> single packet)
        return send_raw(std::array<uint8_t, 4>{CMD_SET_TX, 0x00, 0x00, 0x00});
    }

private:
    template <size_t N>
    bool send_raw(const std::array<uint8_t, N>& tx) noexcept {
        std::array<uint8_t, N> rx{};
        return HAL::spi_transfer(bus_, cs_, tx, rx, 8'000'000U) == hal::BusStatus::OK;
    }

    bool cmd2(uint8_t op, uint8_t arg) noexcept {
        return send_raw(std::array<uint8_t, 2>{op, arg});
    }

    uint8_t bus_;
    hal::GpioPin cs_;
    bool initialized_{false};
};

} // namespace bneat::drivers
