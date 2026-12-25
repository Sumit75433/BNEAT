#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace bneat::firmware {

class AttitudeEstimator {
public:
    static constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
    static constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
    static constexpr double G0      = 9.80665;

    // Body-to-ENU unit quaternion [w, x, y, z]
    std::array<double, 4> q{1.0, 0.0, 0.0, 0.0};

    void reset() noexcept { q = {1.0, 0.0, 0.0, 0.0}; }

    // Update attitude at dt_s using body gyro [deg/s] and body specific force [g].
    // Set on_pad=true during PAD_IDLE/ARMED to align roll/pitch to gravity (rail tilt).
    void update(const float gyro_dps[3], const float accel_g[3],
                double dt_s, bool on_pad) noexcept {
        double wx = static_cast<double>(gyro_dps[0]) * DEG2RAD;
        double wy = static_cast<double>(gyro_dps[1]) * DEG2RAD;
        double wz = static_cast<double>(gyro_dps[2]) * DEG2RAD;

        if (on_pad) {
            const double ax = accel_g[0], ay = accel_g[1], az = accel_g[2];
            const double anorm = std::sqrt(ax * ax + ay * ay + az * az);
            if (anorm > 0.7 && anorm < 1.3) {
                // Expected gravity in body frame = 3rd row of R(q)
                const double gx = 2.0 * (q[1] * q[3] - q[0] * q[2]);
                const double gy = 2.0 * (q[0] * q[1] + q[2] * q[3]);
                const double gz = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
                const double ax_n = ax / anorm, ay_n = ay / anorm, az_n = az / anorm;
                // Proportional tilt correction (kp = 2.0 rad/s)
                constexpr double kp = 2.0;
                wx += kp * (ay_n * gz - az_n * gy);
                wy += kp * (az_n * gx - ax_n * gz);
                wz += kp * (ax_n * gy - ay_n * gx);
            }
        }

        // Quaternion kinematics: dq = 0.5 * q ⊗ [0, wx, wy, wz]
        const double w = q[0], x = q[1], y = q[2], z = q[3];
        q[0] += 0.5 * (-x * wx - y * wy - z * wz) * dt_s;
        q[1] += 0.5 * ( w * wx + y * wz - z * wy) * dt_s;
        q[2] += 0.5 * ( w * wy - x * wz + z * wx) * dt_s;
        q[3] += 0.5 * ( w * wz + x * wy - y * wx) * dt_s;
        normalize();
    }

    void normalize() noexcept {
        const double n = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
        if (n > 1e-12) {
            for (double& v : q) v /= n;
        } else {
            reset();
        }
    }

    // Rotate body-frame specific force [g] to Earth-frame net vertical accel [m/s^2]
    double earth_vertical_accel_mps2(const float accel_body_g[3]) const noexcept {
        const double w = q[0], x = q[1], y = q[2], z = q[3];
        // 3rd row of body-to-ENU DCM projects body vector onto Earth +Up (Z)
        const double r20 = 2.0 * (x * z - w * y);
        const double r21 = 2.0 * (y * z + w * x);
        const double r22 = 1.0 - 2.0 * (x * x + y * y);
        const double az_enu_g = r20 * accel_body_g[0] + r21 * accel_body_g[1] + r22 * accel_body_g[2];
        return (az_enu_g - 1.0) * G0;
    }

    // Angle between vehicle body +Z axis and Earth +Up (Z) in degrees [0..180]
    double tilt_deg() const noexcept {
        const double r22 = std::clamp(1.0 - 2.0 * (q[1]*q[1] + q[2]*q[2]), -1.0, 1.0);
        return std::acos(r22) * RAD2DEG;
    }
};

} // namespace bneat::firmware
