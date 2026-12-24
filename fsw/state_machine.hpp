#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace bneat::fsw {

enum class FlightState : uint8_t {
    PAD_IDLE       = 0,
    ARMED          = 1,
    BOOST_S1       = 2,
    COAST_S1       = 3,
    BOOST_S2       = 4,
    COAST          = 5,
    APOGEE         = 6,
    DROGUE_DESCENT = 7,
    MAIN_DESCENT   = 8,
    LANDED         = 9
};

struct SensorSample {
    double t_s{0.0};
    double accel_z_mps2{0.0};
    double pressure_pa{101325.0};
    double tilt_deg{0.0};
};

struct FlightTelemetry {
    FlightState state{FlightState::PAD_IDLE};
    double alt_m{0.0};
    double vel_z_mps{0.0};
    double accel_z_g{0.0};
    double mach{0.0};
    bool baro_gated{false};
    bool baro_stuck{false};
    bool s2_ign_cmd{false};
    bool s2_inhibited_tilt{false};
    bool drogue_fired{false};
    bool main_fired{false};
};

namespace us76 {
constexpr double R_AIR   = 287.05287;
constexpr double GAMMA   = 1.4;
constexpr double G0      = 9.80665;
constexpr double R_EARTH = 6356766.0;

struct Layer {
    double h_b;
    double t_b;
    double lapse;
    double p_b;
};

constexpr std::array<Layer, 7> LAYERS{{
    {0.0,     288.15, -0.0065, 101325.0},
    {11000.0, 216.65,  0.0000, 22632.06397346291},
    {20000.0, 216.65,  0.0010, 5474.8886696777745},
    {32000.0, 228.65,  0.0028, 868.0186847552279},
    {47000.0, 270.65,  0.0000, 110.90630555496608},
    {51000.0, 270.65, -0.0028, 66.93887311868734},
    {71000.0, 214.65, -0.0020, 3.956420428040732},
}};

inline double speed_of_sound(double alt_m) noexcept {
    const double z = std::clamp(alt_m, 0.0, 86000.0);
    const double h = (R_EARTH * z) / (R_EARTH + z);
    Layer layer = LAYERS[0];
    for (const auto& c : LAYERS) {
        if (h >= c.h_b) layer = c;
        else break;
    }
    const double temp = layer.t_b + layer.lapse * (h - layer.h_b);
    return std::sqrt(GAMMA * R_AIR * temp);
}

inline double pressure_to_altitude(double pressure_pa) noexcept {
    const double p = std::clamp(pressure_pa, 1.0, 101325.0);
    size_t idx = 0;
    for (size_t i = 0; i < LAYERS.size(); ++i) {
        if (p <= LAYERS[i].p_b) idx = i;
        else break;
    }
    const auto& l = LAYERS[idx];
    double h = 0.0;
    if (std::abs(l.lapse) < 1e-12) {
        h = l.h_b - (R_AIR * l.t_b / G0) * std::log(p / l.p_b);
    } else {
        const double t = l.t_b * std::pow(p / l.p_b, -R_AIR * l.lapse / G0);
        h = l.h_b + (t - l.t_b) / l.lapse;
    }
    return (R_EARTH * h) / std::max(1.0, R_EARTH - h);
}
} // namespace us76

class FlightComputer {
public:
    static constexpr double LIFTOFF_ACCEL_G     = 3.5;
    static constexpr double LIFTOFF_HOLD_S      = 0.05;
    static constexpr double S1_MIN_BURN_S       = 1.5;
    static constexpr double S2_MIN_BURN_S       = 0.5;
    static constexpr double BURNOUT_ACCEL_G     = 0.2;
    static constexpr double S2_COAST_DELAY_S    = 4.5;
    static constexpr double S2_IGN_TIMEOUT_S    = 2.0;
    static constexpr double S2_IGN_CONFIRM_G    = 2.5;
    static constexpr double S2_MAX_TILT_DEG     = 20.0;
    static constexpr double APOGEE_HOLD_S       = 0.15;
    static constexpr double LANDED_VEL_MPS      = 1.0;
    static constexpr double LANDED_AGL_M        = 25.0;
    static constexpr double LANDED_HOLD_S       = 0.50;

    static constexpr double TRANSONIC_MACH_LOW  = 0.75;
    static constexpr double TRANSONIC_MACH_HIGH = 1.35;
    static constexpr double BARO_CEILING_ALT_M  = 20000.0;
    static constexpr double BARO_CEILING_PA     = 5500.0;
    static constexpr int    BARO_STUCK_TICKS    = 6;
    static constexpr double BARO_MAX_SLEW_M     = 35.0;

    constexpr FlightComputer(double ground_alt_m = 430.0,
                             double main_deploy_agl_m = 500.0,
                             bool two_stage = true) noexcept
        : ground_alt_m_(ground_alt_m),
          main_deploy_agl_m_(main_deploy_agl_m),
          two_stage_(two_stage),
          h_(ground_alt_m) {}

    bool arm(bool continuity_ok = true) noexcept {
        if (state_ != FlightState::PAD_IDLE || !continuity_ok) return false;
        state_ = FlightState::ARMED;
        liftoff_hold_s_ = 0.0;
        return true;
    }

    bool disarm() noexcept {
        if (state_ != FlightState::ARMED) return false;
        state_ = FlightState::PAD_IDLE;
        liftoff_hold_s_ = 0.0;
        return true;
    }

    FlightState state() const noexcept { return state_; }

    FlightTelemetry step(const SensorSample& sample) noexcept {
        const double dt = has_last_t_
            ? std::clamp(sample.t_s - last_t_, 0.001, 0.1)
            : 0.01;
        has_last_t_ = true;
        last_t_ = sample.t_s;

        const double accel_z_g = sample.accel_z_mps2 / us76::G0;

        // 1. Stuck barometer & slew-rate screening
        if (has_last_p_ && std::abs(sample.pressure_pa - last_p_) < 1e-6) {
            ++baro_stuck_cnt_;
        } else {
            baro_stuck_cnt_ = 0;
        }
        has_last_p_ = true;
        last_p_ = sample.pressure_pa;
        const bool baro_stuck = (baro_stuck_cnt_ >= BARO_STUCK_TICKS);

        const double baro_alt = us76::pressure_to_altitude(sample.pressure_pa);
        const bool baro_slew_ok = (!has_prev_baro_alt_) ||
            (std::abs(baro_alt - prev_baro_alt_) <= BARO_MAX_SLEW_M);
        has_prev_baro_alt_ = true;
        prev_baro_alt_ = baro_alt;

        // 2. 2-State EKF
        const bool in_flight = (state_ != FlightState::PAD_IDLE && state_ != FlightState::ARMED);
        if (in_flight) {
            h_ = std::max(0.0, h_ + vz_ * dt + 0.5 * sample.accel_z_mps2 * dt * dt);
            vz_ += sample.accel_z_mps2 * dt;

            constexpr double q_proc = 1.5;
            const double dt2 = dt * dt;
            const double dt3 = dt2 * dt;
            const double dt4 = dt2 * dt2;
            p00_ += dt * (2.0 * p01_ + dt * p11_) + 0.25 * q_proc * dt4;
            p01_ += dt * p11_ + 0.5 * q_proc * dt3;
            p11_ += q_proc * dt2;
        } else {
            h_ = ground_alt_m_;
            vz_ = 0.0;
        }

        const double a_snd = us76::speed_of_sound(h_);
        const double mach_est = std::abs(vz_) / std::max(a_snd, 250.0);

        const bool baro_gated =
            (mach_est >= TRANSONIC_MACH_LOW && mach_est <= TRANSONIC_MACH_HIGH) ||
            (h_ > BARO_CEILING_ALT_M) ||
            (sample.pressure_pa < BARO_CEILING_PA) ||
            baro_stuck;

        if (in_flight && !baro_gated && baro_slew_ok) {
            const double innov = baro_alt - h_;
            constexpr double r_baro = 25.0;
            const double s_var = p00_ + r_baro;
            const bool is_descent = (state_ == FlightState::DROGUE_DESCENT ||
                                     state_ == FlightState::MAIN_DESCENT ||
                                     state_ == FlightState::LANDED);
            if (is_descent || std::abs(innov) < 4.5 * std::sqrt(s_var)) {
                const double k0 = p00_ / s_var;
                const double k1 = p01_ / s_var;
                h_ += k0 * innov;
                vz_ += k1 * innov;
                p00_ *= (1.0 - k0);
                p01_ *= (1.0 - k0);
                p11_ -= k1 * p01_;
            }
        }

        // 3. Deterministic 10-State FSM
        const double agl = h_ - ground_alt_m_;

        switch (state_) {
            case FlightState::PAD_IDLE:
                break;

            case FlightState::ARMED:
                if (accel_z_g > LIFTOFF_ACCEL_G) {
                    liftoff_hold_s_ += dt;
                    if (liftoff_hold_s_ >= (LIFTOFF_HOLD_S - 1e-9)) {
                        state_ = FlightState::BOOST_S1;
                        burn_s_ = 0.0;
                        vz_ += sample.accel_z_mps2 * liftoff_hold_s_;
                    }
                } else {
                    liftoff_hold_s_ = 0.0;
                }
                break;

            case FlightState::BOOST_S1:
                burn_s_ += dt;
                if (burn_s_ >= (S1_MIN_BURN_S - 1e-9) && accel_z_g < BURNOUT_ACCEL_G) {
                    if (two_stage_) {
                        state_ = FlightState::COAST_S1;
                        coast_s1_s_ = 0.0;
                        apogee_hold_s_ = 0.0;
                    } else {
                        state_ = FlightState::COAST;
                        apogee_hold_s_ = 0.0;
                    }
                }
                break;

            case FlightState::COAST_S1:
                coast_s1_s_ += dt;
                if (vz_ <= 0.0) {
                    apogee_hold_s_ += dt;
                    if (apogee_hold_s_ >= (APOGEE_HOLD_S - 1e-9)) {
                        state_ = FlightState::APOGEE;
                        drogue_fired_ = true;
                        break;
                    }
                } else {
                    apogee_hold_s_ = 0.0;
                }

                if (!s2_ign_cmd_ && !s2_inhibited_tilt_ &&
                    coast_s1_s_ >= (S2_COAST_DELAY_S - 1e-9)) {
                    if (sample.tilt_deg >= S2_MAX_TILT_DEG) {
                        s2_inhibited_tilt_ = true;
                        state_ = FlightState::COAST;
                        apogee_hold_s_ = 0.0;
                        break;
                    }
                    s2_ign_cmd_ = true;
                }

                if (!s2_inhibited_tilt_) {
                    if (coast_s1_s_ >= 1.0 && accel_z_g > S2_IGN_CONFIRM_G) {
                        if (sample.tilt_deg >= S2_MAX_TILT_DEG) {
                            s2_inhibited_tilt_ = true;
                            state_ = FlightState::COAST;
                            apogee_hold_s_ = 0.0;
                        } else {
                            s2_ign_cmd_ = true;
                            state_ = FlightState::BOOST_S2;
                            burn_s_ = 0.0;
                        }
                    } else if (coast_s1_s_ >= (S2_COAST_DELAY_S + S2_IGN_TIMEOUT_S - 1e-9)) {
                        state_ = FlightState::COAST;
                        apogee_hold_s_ = 0.0;
                    }
                }
                break;

            case FlightState::BOOST_S2:
                burn_s_ += dt;
                if (burn_s_ >= (S2_MIN_BURN_S - 1e-9) && accel_z_g < BURNOUT_ACCEL_G) {
                    state_ = FlightState::COAST;
                    apogee_hold_s_ = 0.0;
                }
                break;

            case FlightState::COAST:
                if (vz_ <= 0.0) {
                    apogee_hold_s_ += dt;
                    if (apogee_hold_s_ >= (APOGEE_HOLD_S - 1e-9)) {
                        state_ = FlightState::APOGEE;
                        drogue_fired_ = true;
                    }
                } else {
                    apogee_hold_s_ = 0.0;
                }
                break;

            case FlightState::APOGEE:
                state_ = FlightState::DROGUE_DESCENT;
                break;

            case FlightState::DROGUE_DESCENT: {
                const double baro_agl = baro_alt - ground_alt_m_;
                const bool baro_backup = (!baro_gated) && baro_slew_ok && (baro_agl <= main_deploy_agl_m_);
                if (agl <= main_deploy_agl_m_ || baro_backup) {
                    state_ = FlightState::MAIN_DESCENT;
                    main_fired_ = true;
                    landed_hold_s_ = 0.0;
                }
                break;
            }

            case FlightState::MAIN_DESCENT:
                if (std::abs(vz_) < LANDED_VEL_MPS && agl < LANDED_AGL_M) {
                    landed_hold_s_ += dt;
                    if (landed_hold_s_ >= (LANDED_HOLD_S - 1e-9)) {
                        state_ = FlightState::LANDED;
                    }
                } else {
                    landed_hold_s_ = 0.0;
                }
                break;

            case FlightState::LANDED:
                break;
        }

        return FlightTelemetry{
            state_, h_, vz_, accel_z_g, mach_est,
            baro_gated, baro_stuck, s2_ign_cmd_,
            s2_inhibited_tilt_, drogue_fired_, main_fired_
        };
    }

private:
    double ground_alt_m_;
    double main_deploy_agl_m_;
    bool two_stage_;

    FlightState state_{FlightState::PAD_IDLE};
    double h_;
    double vz_{0.0};
    double p00_{4.0}, p01_{0.0}, p11_{1.0};

    bool has_last_t_{false};
    double last_t_{0.0};
    bool has_last_p_{false};
    double last_p_{0.0};
    bool has_prev_baro_alt_{false};
    double prev_baro_alt_{0.0};
    int baro_stuck_cnt_{0};

    double liftoff_hold_s_{0.0};
    double burn_s_{0.0};
    double coast_s1_s_{0.0};
    double apogee_hold_s_{0.0};
    double landed_hold_s_{0.0};

    bool s2_ign_cmd_{false};
    bool s2_inhibited_tilt_{false};
    bool drogue_fired_{false};
    bool main_fired_{false};
};

} // namespace bneat::fsw
