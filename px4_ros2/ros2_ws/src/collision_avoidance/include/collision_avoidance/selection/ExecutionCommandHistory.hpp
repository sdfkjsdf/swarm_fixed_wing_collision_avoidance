#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <collision_avoidance/estimation/trajectory_prediction/PredictTypes.hpp>

namespace collision_avoidance::selection
{
struct ExecutionPublication
{
    std::uint64_t stamp{};
    estimation::PredictInput input{};
    float roll_setpoint{};
    bool valid{};
};

// Store heartbeats including gap markers. Peer batch and live packets may arrive out of order.
class ExecutionCommandHistory
{
public:
    void observe(ExecutionPublication publication) noexcept
    {
        if (!publication.stamp) return;
        auto end = entries_.begin() + size_;
        const auto it = std::lower_bound(entries_.begin(), end, publication.stamp,
            [](const ExecutionPublication & e, std::uint64_t stamp) { return e.stamp < stamp; });
        if (it != end && it->stamp == publication.stamp) {
            *it = publication;
        } else if (size_ < entries_.size()) {
            std::move_backward(it, end, end + 1);
            *it = publication;
            ++size_;
        } else if (it != entries_.begin()) {
            std::move(entries_.begin() + 1, it, entries_.begin());
            *(it - 1) = publication;
        }
    }

    const ExecutionPublication * at(std::uint64_t now, std::uint64_t age) const noexcept
    {
        const auto it = std::upper_bound(entries_.begin(), entries_.begin() + size_, now,
            [](std::uint64_t stamp, const ExecutionPublication & e) { return stamp < e.stamp; });
        if (it == entries_.begin()) return nullptr;
        const auto & e = *(it - 1);
        return e.valid && now - e.stamp <= age ? &e : nullptr;
    }
private:
    std::array<ExecutionPublication, 32> entries_{};
    std::size_t size_{};
};
}  // namespace collision_avoidance::selection
