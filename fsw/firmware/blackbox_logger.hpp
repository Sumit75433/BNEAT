#pragma once
#include "telemetry_codec.hpp"
#include <array>
#include <cstdint>

namespace bneat::firmware {

template <size_t Capacity = 1024>
class BlackboxRingBuffer {
public:
    void push(const std::array<uint8_t, comms::PACKET_SIZE>& frame) noexcept {
        ring_[head_] = frame;
        head_ = (head_ + 1U) % Capacity;
        if (count_ < Capacity) ++count_;
    }

    size_t size() const noexcept { return count_; }

    const std::array<uint8_t, comms::PACKET_SIZE>& at_oldest(size_t idx) const noexcept {
        const size_t start = (count_ == Capacity) ? head_ : 0U;
        return ring_[(start + idx) % Capacity];
    }

    void clear() noexcept { head_ = 0; count_ = 0; }

private:
    std::array<std::array<uint8_t, comms::PACKET_SIZE>, Capacity> ring_{};
    size_t head_{0};
    size_t count_{0};
};

struct Watchdog {
    static void init(uint32_t timeout_ms = 250U) noexcept {
        (void)timeout_ms;
        // STM32H7: configure IWDG1; Teensy 4.1: WDT_T4<WDT1>
    }
    static void kick() noexcept {
        // STM32H7: HAL_IWDG_Refresh(&hiwdg1); Teensy 4.1: wdt.feed();
    }
};

} // namespace bneat::firmware
