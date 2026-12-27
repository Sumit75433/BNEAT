#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace bneat::firmware {

struct RtTaskStats {
    uint32_t period_us{10'000U};
    uint32_t budget_us{2'000U};
    uint32_t last_run_us{0U};
    uint32_t last_exec_us{0U};
    uint32_t wcet_us{0U};
    uint32_t run_count{0U};
    uint32_t deadline_misses{0U};
};

template <size_t MaxTasks = 8>
class DeterministicScheduler {
public:
    using TaskFn = void(*)() noexcept;

    bool register_task(TaskFn fn, uint32_t period_us, uint32_t budget_us) noexcept {
        if (count_ >= MaxTasks || fn == nullptr || period_us == 0U) return false;
        tasks_[count_] = fn;
        stats_[count_] = RtTaskStats{period_us, budget_us, 0U, 0U, 0U, 0U, 0U};
        ++count_;
        return true;
    }

    // Call in main loop; executes ready tasks in static priority order (0 = highest)
    template <typename ClockFn>
    void tick(ClockFn&& micros_now) noexcept {
        for (size_t i = 0; i < count_; ++i) {
            const uint32_t t0 = micros_now();
            if (stats_[i].run_count == 0U || (t0 - stats_[i].last_run_us) >= stats_[i].period_us) {
                stats_[i].last_run_us = t0;
                tasks_[i]();
                const uint32_t exec_us = micros_now() - t0;
                stats_[i].last_exec_us = exec_us;
                if (exec_us > stats_[i].wcet_us) stats_[i].wcet_us = exec_us;
                if (exec_us > stats_[i].budget_us) ++stats_[i].deadline_misses;
                ++stats_[i].run_count;
            }
        }
    }

    size_t task_count() const noexcept { return count_; }
    const RtTaskStats& stats(size_t idx) const noexcept { return stats_[idx]; }

private:
    std::array<TaskFn, MaxTasks>      tasks_{};
    std::array<RtTaskStats, MaxTasks> stats_{};
    size_t count_{0};
};

} // namespace bneat::firmware
