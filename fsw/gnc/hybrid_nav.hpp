#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace bneat::gnc {

struct NavState {
    std::array<double, 3> pos_enu_m{0.0, 0.0, 0.0};
    std::array<double, 3> vel_enu_mps{0.0, 0.0, 0.0};
    double accel_bias_z_mps2{0.0};
    bool   gnss_rejected{false};
    bool   baro_rejected{false};
};

class HybridNavFilter {
public:
    static constexpr double CHI2_GATE_1D = 9.0; // 3-sigma Mahalanobis gate

    explicit HybridNavFilter(double launch_alt_m = 430.0) noexcept {
        reset(launch_alt_m);
    }

    void reset(double launch_alt_m = 430.0) noexcept {
        st_ = NavState{};
        st_.pos_enu_m[2] = launch_alt_m;
        p_pos_ = {4.0, 4.0, 4.0};
        p_vel_ = {1.0, 1.0, 1.0};
        p_bias_z_ = 0.05;
    }

    // 100 Hz INS mechanization step (Earth-frame net acceleration [m/s^2])
    void predict(const std::array<double, 3>& accel_enu_mps2, double dt_s) noexcept {
        if (dt_s <= 0.0) return;
        const std::array<double, 3> a_corr{
            accel_enu_mps2[0],
            accel_enu_mps2[1],
            accel_enu_mps2[2] - st_.accel_bias_z_mps2,
        };
        for (size_t i = 0; i < 3; ++i) {
            st_.pos_enu_m[i] += st_.vel_enu_mps[i] * dt_s + 0.5 * a_corr[i] * dt_s * dt_s;
            st_.vel_enu_mps[i] += a_corr[i] * dt_s;
            p_pos_[i] += p_vel_[i] * dt_s * dt_s + 0.02 * dt_s;
            p_vel_[i] += 0.25 * dt_s;
        }
        p_bias_z_ += 1e-4 * dt_s;
    }

    // GNSS 3D position + velocity update with Mahalanobis outlier rejection
    bool update_gnss(const std::array<double, 3>& gnss_pos_enu_m,
                     const std::array<double, 3>& gnss_vel_enu_mps,
                     double r_pos_m2 = 9.0,
                     double r_vel_m2s2 = 0.25) noexcept {
        st_.gnss_rejected = false;
        for (size_t i = 0; i < 3; ++i) {
            const double innov = gnss_pos_enu_m[i] - st_.pos_enu_m[i];
            const double s = p_pos_[i] + r_pos_m2;
            if ((innov * innov) / s > CHI2_GATE_1D) {
                st_.gnss_rejected = true;
                return false;
            }
        }
        for (size_t i = 0; i < 3; ++i) {
            const double k_p = p_pos_[i] / (p_pos_[i] + r_pos_m2);
            st_.pos_enu_m[i] += k_p * (gnss_pos_enu_m[i] - st_.pos_enu_m[i]);
            p_pos_[i] *= (1.0 - k_p);

            const double k_v = p_vel_[i] / (p_vel_[i] + r_vel_m2s2);
            st_.vel_enu_mps[i] += k_v * (gnss_vel_enu_mps[i] - st_.vel_enu_mps[i]);
            p_vel_[i] *= (1.0 - k_v);
        }
        return true;
    }

    // Barometric altitude update with Mahalanobis gate + Z-bias estimation
    bool update_baro(double baro_alt_m, double r_baro_m2 = 16.0) noexcept {
        const double innov = baro_alt_m - st_.pos_enu_m[2];
        const double s = p_pos_[2] + r_baro_m2;
        if ((innov * innov) / s > CHI2_GATE_1D) {
            st_.baro_rejected = true;
            return false;
        }
        st_.baro_rejected = false;
        const double k_p = p_pos_[2] / s;
        st_.pos_enu_m[2] += k_p * innov;
        p_pos_[2] *= (1.0 - k_p);

        // Gently pull vertical accel bias toward zero residual
        const double k_b = p_bias_z_ / (s + 100.0);
        st_.accel_bias_z_mps2 = std::clamp(st_.accel_bias_z_mps2 - k_b * innov, -1.5, 1.5);
        return true;
    }

    const NavState& state() const noexcept { return st_; }

private:
    NavState st_{};
    std::array<double, 3> p_pos_{4.0, 4.0, 4.0};
    std::array<double, 3> p_vel_{1.0, 1.0, 1.0};
    double p_bias_z_{0.05};
};

} // namespace bneat::gnc
