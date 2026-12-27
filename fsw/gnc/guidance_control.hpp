#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace bneat::gnc {

struct TvcCommand {
    double pitch_gimbal_rad{0.0};
    double yaw_gimbal_rad{0.0};
    double throttle{1.0};
};

struct GuidanceTarget {
    double desired_pitch_rad{0.0};
    double desired_yaw_rad{0.0};
    std::array<double, 3> accel_cmd_enu{0.0, 0.0, 0.0};
};

class ActiveGuidance {
public:
    static constexpr double G0 = 9.80665;
    static constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

    // Ascent pitch-over program: hold vertical below alt_kick_m, then pitch smoothly
    static GuidanceTarget ascent_pitch_program(double alt_agl_m, double target_pitch_deg = 8.0) noexcept {
        GuidanceTarget tgt{};
        if (alt_agl_m < 150.0) {
            tgt.desired_pitch_rad = 0.0;
        } else if (alt_agl_m < 2500.0) {
            const double u = (alt_agl_m - 150.0) / 2350.0;
            tgt.desired_pitch_rad = target_pitch_deg * DEG2RAD * (u * u * (3.0 - 2.0 * u));
        } else {
            tgt.desired_pitch_rad = target_pitch_deg * DEG2RAD;
        }
        return tgt;
    }

    // Closed-form ZEM/ZEV powered-descent guidance (fuel-optimal pinpoint landing)
    static GuidanceTarget powered_descent_zem_zev(
        const std::array<double, 3>& r_enu,
        const std::array<double, 3>& v_enu,
        const std::array<double, 3>& r_target,
        const std::array<double, 3>& v_target,
        double t_go_s) noexcept {
        GuidanceTarget tgt{};
        const double tg = std::max(0.5, t_go_s);
        const std::array<double, 3> g_vec{0.0, 0.0, -G0};

        for (size_t i = 0; i < 3; ++i) {
            const double zem = r_target[i] - (r_enu[i] + v_enu[i] * tg + 0.5 * g_vec[i] * tg * tg);
            const double zev = v_target[i] - (v_enu[i] + g_vec[i] * tg);
            tgt.accel_cmd_enu[i] = (6.0 / (tg * tg)) * zem - (2.0 / tg) * zev - g_vec[i];
        }
        const double az = std::max(0.5 * G0, tgt.accel_cmd_enu[2]);
        tgt.desired_pitch_rad = std::clamp(std::atan2(tgt.accel_cmd_enu[0], az), -25.0 * DEG2RAD, 25.0 * DEG2RAD);
        tgt.desired_yaw_rad   = std::clamp(std::atan2(tgt.accel_cmd_enu[1], az), -25.0 * DEG2RAD, 25.0 * DEG2RAD);
        return tgt;
    }
};

class TvcPidController {
public:
    static constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

    double kp{1.6};
    double ki{0.25};
    double kd{0.35};
    double max_gimbal_rad{8.0 * DEG2RAD};
    double max_slew_rad_s{120.0 * DEG2RAD};

    void reset() noexcept {
        int_pitch_ = 0.0;
        int_yaw_ = 0.0;
        prev_cmd_ = TvcCommand{};
    }

    // Gain-scheduled TVC PID: scales authority inversely with dynamic pressure q_dyn_kpa
    TvcCommand update(double pitch_err_rad, double yaw_err_rad,
                      double pitch_rate_rad_s, double yaw_rate_rad_s,
                      double q_dyn_kpa, double dt_s) noexcept {
        if (dt_s <= 0.0) return prev_cmd_;
        const double gain_sched = 1.0 / (1.0 + 0.004 * std::max(0.0, q_dyn_kpa));

        int_pitch_ = std::clamp(int_pitch_ + pitch_err_rad * dt_s, -0.25, 0.25);
        int_yaw_   = std::clamp(int_yaw_   + yaw_err_rad   * dt_s, -0.25, 0.25);

        const double raw_p = gain_sched * (kp * pitch_err_rad + ki * int_pitch_ - kd * pitch_rate_rad_s);
        const double raw_y = gain_sched * (kp * yaw_err_rad   + ki * int_yaw_   - kd * yaw_rate_rad_s);

        const double sat_p = std::clamp(raw_p, -max_gimbal_rad, max_gimbal_rad);
        const double sat_y = std::clamp(raw_y, -max_gimbal_rad, max_gimbal_rad);

        const double max_step = max_slew_rad_s * dt_s;
        prev_cmd_.pitch_gimbal_rad += std::clamp(sat_p - prev_cmd_.pitch_gimbal_rad, -max_step, max_step);
        prev_cmd_.yaw_gimbal_rad   += std::clamp(sat_y - prev_cmd_.yaw_gimbal_rad,   -max_step, max_step);
        return prev_cmd_;
    }

private:
    double int_pitch_{0.0};
    double int_yaw_{0.0};
    TvcCommand prev_cmd_{};
};

} // namespace bneat::gnc
