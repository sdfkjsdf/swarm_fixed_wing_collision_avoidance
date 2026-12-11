#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include <collision_avoidance/selection/CpaGuardReturn.hpp>

namespace collision_avoidance::selection
{

// Wadley et al. (2013), IV.A: compare future closest approach with the
// original activation criterion. This stage never predicts a guidance command.
// Pair membership and data freshness are project-specific safeguards.
class DcpaTermination
{
public:
    using Vector = CpaGuardReturn::Vector;
    using Budgets = CpaGuardReturn::Budgets;

    void addThreats(std::uint64_t now_us, std::uint32_t mask, const Budgets & masd_m) noexcept
    {
        const auto added = mask & ~m_affected;
        for (std::size_t id = 0; id < m_entries.size(); ++id) {
            if (added & (std::uint32_t{1} << id)) {
                m_entries[id] = {now_us, masd_m[id]};
            }
        }
        m_affected |= mask;
    }

    std::uint32_t affected() const noexcept { return m_affected; }

    // The EKF measurement must postdate the encounter even when the state
    // has already been propagated from the fusion horizon to publication.
    bool observedSinceEntry(std::size_t id, std::uint64_t sample_us) const noexcept
    {
        return id < m_entries.size() && m_entries[id].stamp_us
            && sample_us > m_entries[id].stamp_us;
    }

    bool pairClear(std::size_t id, std::uint64_t now_us, std::uint64_t oldest_us,
                   std::uint64_t max_age_us, const Vector & position,
                   const Vector & velocity) const noexcept
    {
        return distanceClear(id, now_us, oldest_us, max_age_us,
                             CpaGuardReturn::closest(position, velocity));
    }

    bool distanceClear(std::size_t id, std::uint64_t now_us, std::uint64_t oldest_us,
                       std::uint64_t max_age_us, double distance) const noexcept
    {
        if (id >= m_entries.size() || !(m_affected & (std::uint32_t{1} << id))) {
            return false;
        }
        const auto & entry = m_entries[id];
        if (!observedSinceEntry(id, oldest_us)
            || !CpaGuardReturn::fresh(now_us, oldest_us, max_age_us)
            || !std::isfinite(entry.masd_m) || entry.masd_m <= 0.0) {
            return false;
        }
        return std::isfinite(distance) && distance > entry.masd_m;
    }

private:
    struct Entry {
        std::uint64_t stamp_us{};
        double masd_m{};
    };
    std::uint32_t m_affected{};
    std::array<Entry, kMaximumSelectionAircraft> m_entries{};
};

}  // namespace collision_avoidance::selection
