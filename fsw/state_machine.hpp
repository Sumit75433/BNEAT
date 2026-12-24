#pragma once
#include <cstdint>
#include <cmath>

namespace bneat::fsw {

enum class FlightState : uint8_t {
    PAD_IDLE = 0,
    ARMED = 1,
    BOOST_S1 = 2,
    COAST_S1 = 3,
    BOOST_S2 = 4,
    COAST = 5,
    APOGEE = 6,
    DROGUE_DESCENT = 7,
    MAIN_DESCENT = 8,
    LANDED = 9
};

struct ImuBaroFrame {
    uint32_t mission_ms;
    float accel_z_mps2;  // Earth-frame vertical accel (gravity subtracted)
    float pressure_pa;   // Static barometer pressure [Pa]
    float baro_alt_m;    // Converted barometric altitude ASL [m]
    float speed_of_sound_mps;
};

struct PyroOutputs {
    bool fire_drogue{false};
    bool fire_main{false};
};

class EmbeddedFlightComputer {
public:
    explicit EmbeddedFlightComputer(float ground_alt_m = 430.0f, float main_agl_m = 500.0f, bool two_stage = true)
        : ground_alt_m_(ground_alt_m), main_agl_m_(main_agl_m), two_stage_(two_stage), h_(ground_alt_m) {}

    PyroOutputs tick_100hz(const ImuBaroFrame& in) {
        constexpr float dt = 0.01f;
        // EKF Predict
        h_ += v_ * dt + 0.5f * in.accel_z_mps2 * dt * dt;
        v_ += in.accel_z_mps2 * dt;
        const float q = 0.35f;
        const float p00 = p00_ + dt * (p10_ + p01_) + dt * dt * p11_ + 0.25f * dt * dt * dt * dt * q;
        const float p01 = p01_ + dt * p11_ + 0.5f * dt * dt * dt * q;
        const float p10 = p10_ + dt * p11_ + 0.5f * dt * dt * dt * q;
        const float p11 = p11_ + dt * dt * q;
        p00_ = p00; p01_ = p01; p10_ = p10; p11_ = p11;

        // Hard-gate barometer during transonic shock (M 0.75-1.35) or above 20 km ceiling
        const float mach = std::fabs(v_) / std::fmax(in.speed_of_sound_mps, 250.0f);
        const bool gated = (mach >= 0.75f && mach <= 1.35f) || (h_ > 20000.0f) || (in.pressure_pa < 5500.0f);
        if (!gated) {
            constexpr float r_baro = 4.0f;
            const float y = in.baro_alt_m - h_;
            const float s = p00_ + r_baro;
            const float k0 = p00_ / s;
            const float k1 = p10_ / s;
            h_ += k0 * y;
            v_ += k1 * y;
            const float np00 = (1.0f - k0) * p00_;
            const float np01 = (1.0f - k0) * p01_;
            const float np10 = p10_ - k1 * p00_;
            const float np11 = p11_ - k1 * p01_;
            p00_ = np00; p01_ = np01; p10_ = np10; p11_ = np11;
        }

        PyroOutputs out{};
        const float az_g = in.accel_z_mps2 / 9.80665f;
        const float agl = h_ - ground_alt_m_;

        switch (state_) {
            case FlightState::ARMED:
                if (az_g > 3.5f && ++counter_ >= 5) {
                    state_ = FlightState::BOOST_S1;
                    state_enter_ms_ = in.mission_ms;
                    counter_ = 0;
                }
                break;
            case FlightState::BOOST_S1:
                if ((in.mission_ms - state_enter_ms_) > 1500 && az_g < 0.2f) {
                    state_ = two_stage_ ? FlightState::COAST_S1 : FlightState::COAST;
                    state_enter_ms_ = in.mission_ms;
                }
                break;
            case FlightState::COAST_S1:
                if (az_g > 2.5f) {
                    state_ = FlightState::BOOST_S2;
                    state_enter_ms_ = in.mission_ms;
                }
                break;
            case FlightState::BOOST_S2:
                if ((in.mission_ms - state_enter_ms_) > 1500 && az_g < 0.2f) {
                    state_ = FlightState::COAST;
                    state_enter_ms_ = in.mission_ms;
                }
                break;
            case FlightState::COAST:
                if (v_ <= 0.0f && (in.mission_ms - state_enter_ms_) > 5000) {
                    if (++counter_ >= 15) {
                        state_ = FlightState::APOGEE;
                        out.fire_drogue = true;
                        counter_ = 0;
                    }
                } else {
                    counter_ = 0;
                }
                break;
            case FlightState::APOGEE:
                state_ = FlightState::DROGUE_DESCENT;
                break;
            case FlightState::DROGUE_DESCENT:
                if (agl <= main_agl_m_ && v_ < -2.0f) {
                    out.fire_main = true;
                    state_ = FlightState::MAIN_DESCENT;
                }
                break;
            case FlightState::MAIN_DESCENT:
                if (agl < 25.0f && std::fabs(v_) < 1.0f && ++counter_ >= 50) {
                    state_ = FlightState::LANDED;
                }
                break;
            default:
                break;
        }
        return out;
    }

    FlightState state() const { return state_; }
    float altitude_m() const { return h_; }
    float velocity_mps() const { return v_; }

private:
    float ground_alt_m_;
    float main_agl_m_;
    bool two_stage_;
    FlightState state_{FlightState::ARMED};
    uint32_t state_enter_ms_{0};
    uint16_t counter_{0};
    float h_{0.0f}, v_{0.0f};
    float p00_{1.0f}, p01_{0.0f}, p10_{0.0f}, p11_{0.5f};
};

}  // namespace bneat::fsw
