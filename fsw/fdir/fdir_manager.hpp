#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace bneat::fdir {

enum class RecoveryAction : uint8_t {
    NONE = 0,
    ISOLATE_SENSOR,
    SWITCH_BACKUP_LINK,
    INHIBIT_STAGE2,
    ABORT_SAFE_RECOVERY,
};

struct TmrVoteResult {
    double  voted_value{0.0};
    int8_t  isolated_channel{-1}; // -1 = all healthy, 0/1/2 = isolated outlier
    bool    all_failed{false};
};

class FdirManager {
public:
    static constexpr uint16_t IMU_FAIL_ABORT_TICKS = 5U;

    // Triple Modular Redundancy (TMR) mid-value voter with outlier isolation
    static TmrVoteResult vote_tmr(const std::array<double, 3>& vals, double tol) noexcept {
        TmrVoteResult res{};
        if (!std::isfinite(tol) || tol < 0.0) {
            res.all_failed = true;
            return res;
        }

        const bool f0 = std::isfinite(vals[0]);
        const bool f1 = std::isfinite(vals[1]);
        const bool f2 = std::isfinite(vals[2]);

        const bool ok01 = f0 && f1 && (std::abs(vals[0] - vals[1]) <= tol);
        const bool ok12 = f1 && f2 && (std::abs(vals[1] - vals[2]) <= tol);
        const bool ok02 = f0 && f2 && (std::abs(vals[0] - vals[2]) <= tol);

        auto pair_avg = [](double a, double b) noexcept -> double {
            return a + 0.5 * (b - a);
        };

        if (ok01 && ok12 && ok02) {
            res.voted_value = vals[0] + ((vals[1] - vals[0]) + (vals[2] - vals[0])) / 3.0;
            return res;
        }
        // Two-pair overlapping agreement: select the shared median channel
        if (ok01 && ok02 && !ok12) {
            res.voted_value = vals[0];
            return res;
        }
        if (ok01 && ok12 && !ok02) {
            res.voted_value = vals[1];
            return res;
        }
        if (ok02 && ok12 && !ok01) {
            res.voted_value = vals[2];
            return res;
        }
        // Single-pair agreement: isolate the single outlier channel
        if (ok01 && !ok12 && !ok02) {
            res.voted_value = pair_avg(vals[0], vals[1]);
            res.isolated_channel = 2;
            return res;
        }
        if (ok12 && !ok01 && !ok02) {
            res.voted_value = pair_avg(vals[1], vals[2]);
            res.isolated_channel = 0;
            return res;
        }
        if (ok02 && !ok01 && !ok12) {
            res.voted_value = pair_avg(vals[0], vals[2]);
            res.isolated_channel = 1;
            return res;
        }
        res.all_failed = true;
        return res;
    }

    // Evaluate real-time vehicle health and return highest-priority recovery action
    RecoveryAction evaluate(bool imu_all_failed, bool primary_link_lost,
                            double tilt_deg, uint16_t vbat_mv) noexcept {
        if (imu_all_failed) {
            if (imu_fail_ticks_ < IMU_FAIL_ABORT_TICKS) {
                ++imu_fail_ticks_;
            }
        } else {
            imu_fail_ticks_ = 0U;
        }

        if (imu_fail_ticks_ >= IMU_FAIL_ABORT_TICKS || vbat_mv < 6400U) {
            last_action_ = RecoveryAction::ABORT_SAFE_RECOVERY;
            return last_action_;
        }
        if (tilt_deg >= 20.0) {
            last_action_ = RecoveryAction::INHIBIT_STAGE2;
            return last_action_;
        }
        if (primary_link_lost) {
            last_action_ = RecoveryAction::SWITCH_BACKUP_LINK;
            return last_action_;
        }
        last_action_ = RecoveryAction::NONE;
        return last_action_;
    }

    RecoveryAction last_action() const noexcept { return last_action_; }

private:
    uint16_t imu_fail_ticks_{0};
    RecoveryAction last_action_{RecoveryAction::NONE};
};

} // namespace bneat::fdir
