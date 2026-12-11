#pragma once

#include <chrono>
#include <cstdint>
#include <limits>

#include <mutex>
#include <atomic>

namespace collision_avoidance::selection
{
// Only the receiver's wall clock needs mapping. PX4 state and intent stamps
// are already in the DDS agent's time domain.
struct EvaluationTime {
    std::int64_t wall_us{};
    std::uint64_t reference_us{}; // zero means no trustworthy mapping
    std::int64_t uncertainty_us{};
};

inline constexpr std::uint64_t control_period_us = 50'000;

inline std::uint64_t controlFrame(std::uint64_t reference) noexcept
{
    return reference - reference % control_period_us;
}

class EvaluationClock
{
public:
    struct Mapping {
        std::int64_t local_wall_us{}, local_steady_us{}, local_minus_agent_us{}, uncertainty_us{};
    };

    explicit EvaluationClock(bool local_agent, bool simulation = false) : local_(local_agent), simulation_(simulation) {}

    void observeSimulationTime(std::uint64_t stamp) noexcept
    {
        if (simulation_ && stamp > simulation_us_.load()) simulation_us_.store(stamp);
    }

    // ROS timer is the only producer. No file or SSH operations on the worker.
    bool publish(Mapping mapping) noexcept
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        latest_ = mapping;
        return true;
    }

    EvaluationTime sample() noexcept
    {
        using namespace std::chrono;
        const auto wall = duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
        const auto steady = duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
        return at(wall, steady);
    }

    EvaluationTime at(std::int64_t wall, std::int64_t steady) noexcept
    {
        if (simulation_) return {wall, simulation_us_.load(), 0};
        if (wall <= 0 || steady <= 0) return {};
        if (local_) return {wall, static_cast<std::uint64_t>(wall), 0};
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto & m = latest_;
        // Hybrid bench limits. Refuse stale probes, clock steps and loose bounds.
        constexpr std::int64_t lifetime_us = 3'000'000, max_error_us = 2'500;
        if (m.local_wall_us <= 0 || m.local_steady_us <= 0 || m.uncertainty_us < 0
            || m.uncertainty_us > max_error_us || steady < m.local_steady_us
            || steady - m.local_steady_us > lifetime_us || wall < m.local_wall_us
            || wall - m.local_wall_us > lifetime_us
            || m.local_minus_agent_us >= wall
            || m.local_minus_agent_us < wall - std::numeric_limits<std::int64_t>::max()) {
            return {wall, 0, m.uncertainty_us};
        }
        const auto step = (wall - m.local_wall_us) - (steady - m.local_steady_us);
        if (step > max_error_us || step < -max_error_us) return {wall, 0, m.uncertainty_us};
        return {wall, static_cast<std::uint64_t>(wall - m.local_minus_agent_us), m.uncertainty_us};
    }

private:
    const bool local_, simulation_;
    std::atomic<std::uint64_t> simulation_us_{0};
    std::mutex mutex_;
    Mapping latest_{};
};
}  // namespace collision_avoidance::selection
