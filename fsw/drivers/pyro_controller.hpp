#pragma once
#include "../hal/bneat_hal.hpp"
#include <array>
#include <cstdint>

namespace bneat::drivers {

enum class PyroEvent : uint8_t {
    S2_IGNITION = 0,
    DROGUE      = 1,
    MAIN        = 2
};

enum class ChannelState : uint8_t {
    SAFE = 0,
    ARMED,
    FIRING,
    FIRED_LOCKOUT,
    FAULT_OPEN_CIRCUIT,
    LOCKOUT_TILT_EXCEEDED
};

struct PyroChannelCfg {
    hal::GpioPin fire_pin{};
    uint8_t      continuity_adc_ch{0};
    uint16_t     min_continuity_mv{450};
    uint32_t     fire_duration_us{1'500'000U};
};

template <typename HAL = bneat::hal::PlatformHAL>
class PyroBank {
public:
    static constexpr uint32_t ARM_MAGIC          = 0xB4EA7A55U;
    static constexpr float    S2_MAX_TILT_DEG    = 20.0f; // BNEAT ICD hard lockout

    explicit PyroBank(const std::array<PyroChannelCfg, 6>& cfgs) noexcept : cfgs_(cfgs) {
        for (const auto& c : cfgs_) HAL::gpio_write(c.fire_pin, false);
    }

    bool check_continuity(size_t ch) noexcept {
        const bool ok = HAL::adc_read_mv(cfgs_[ch].continuity_adc_ch) >= cfgs_[ch].min_continuity_mv;
        cont_ok_[ch] = ok;
        if (!ok && states_[ch] == ChannelState::ARMED) states_[ch] = ChannelState::FAULT_OPEN_CIRCUIT;
        return ok;
    }

    bool arm_all(uint32_t magic, bool hw_arm_switch_closed) noexcept {
        if (magic != ARM_MAGIC || !hw_arm_switch_closed) return false;
        bool any_pair_ready = true;
        for (size_t ev = 0; ev < 3; ++ev) {
            bool pri = check_continuity(ev * 2);
            bool bak = check_continuity(ev * 2 + 1);
            if (pri) states_[ev * 2]     = ChannelState::ARMED;
            if (bak) states_[ev * 2 + 1] = ChannelState::ARMED;
            any_pair_ready = any_pair_ready && (pri || bak);
        }
        arm_token_ = any_pair_ready ? magic : 0U;
        return any_pair_ready;
    }

    void disarm_all() noexcept {
        arm_token_ = 0U;
        for (size_t i = 0; i < 6; ++i) {
            HAL::gpio_write(cfgs_[i].fire_pin, false);
            if (states_[i] != ChannelState::FIRED_LOCKOUT) states_[i] = ChannelState::SAFE;
        }
    }

    // Returns active channel index [0..5] fired, or -1 if inhibited/failed
    int8_t fire_event(PyroEvent ev, uint32_t magic, float vehicle_tilt_deg = 0.0f,
                      bool* used_backup = nullptr) noexcept {
        if (used_backup) *used_backup = false;
        if (magic != ARM_MAGIC || arm_token_ != ARM_MAGIC) return -1;

        const size_t pri = static_cast<size_t>(ev) * 2U;
        const size_t bak = pri + 1U;

        if (ev == PyroEvent::S2_IGNITION && vehicle_tilt_deg >= S2_MAX_TILT_DEG) {
            states_[pri] = ChannelState::LOCKOUT_TILT_EXCEEDED;
            states_[bak] = ChannelState::LOCKOUT_TILT_EXCEEDED;
            return -1;
        }

        if (try_fire_channel(pri)) return static_cast<int8_t>(pri);
        if (try_fire_channel(bak)) {
            if (used_backup) *used_backup = true;
            return static_cast<int8_t>(bak);
        }
        return -1;
    }

    void poll() noexcept {
        const uint32_t now = HAL::micros_now();
        for (size_t i = 0; i < 6; ++i) {
            if (states_[i] == ChannelState::FIRING &&
                (now - fire_start_us_[i]) >= cfgs_[i].fire_duration_us) {
                HAL::gpio_write(cfgs_[i].fire_pin, false);
                states_[i] = ChannelState::FIRED_LOCKOUT;
            }
        }
    }

    ChannelState state(size_t ch) const noexcept { return states_[ch]; }

private:
    bool try_fire_channel(size_t ch) noexcept {
        if (states_[ch] != ChannelState::ARMED || !check_continuity(ch)) return false;
        fire_start_us_[ch] = HAL::micros_now();
        states_[ch] = ChannelState::FIRING;
        HAL::gpio_write(cfgs_[ch].fire_pin, true);
        return true;
    }

    std::array<PyroChannelCfg, 6> cfgs_;
    std::array<ChannelState, 6>   states_{};
    std::array<uint32_t, 6>       fire_start_us_{};
    std::array<bool, 6>           cont_ok_{};
    uint32_t arm_token_{0};
};

} // namespace bneat::drivers
