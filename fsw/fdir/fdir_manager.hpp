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
    // Triple Modular Redundancy (TMR) mid-value voter with outlier isolation
    static TmrVoteResult vote_tmr(const std::array<double, 3>& vals, double tol) noexcept {
        TmrVoteResult res{};
        const double d01 = std::abs(vals[0] - vals[1]);
        const double d12 = std::abs(vals[1] - vals[2]);
        const double d02 = std::abs(vals[0] - vals[2]);

        const bool ok01 = d01 <= tol;
        const bool ok12 = d12 <= tol;
        const bool ok02 = d02 <= tol;

        if (ok01 && ok12 && ok02) {
            res.voted_value = (vals[0] + vals[1] + vals[2]) / 3.0;
            return res;
        }
        if (ok01 && !ok12 && !ok02) {
            res.voted_value = 0.5 * (vals[0] + vals[1]);
            res.isolated_channel = 2;
            return res;
        }
        if (ok12 && !ok01 && !ok02) {
            res.voted_value = 0.5 * (vals[1] + vals[2]);
            res.isolated_channel = 0;
            return res;
        }
        if (ok02 && !ok01 && !ok12) {
            res.voted_value = 0.5 * (vals[0] + vals[2]);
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
            ++imu_fail_ticks_;
        } else {
            imu_fail_ticks_ = 0;
        }

        if (imu_fail_ticks_ >= 5U || vbat_mv < 6400U) {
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
