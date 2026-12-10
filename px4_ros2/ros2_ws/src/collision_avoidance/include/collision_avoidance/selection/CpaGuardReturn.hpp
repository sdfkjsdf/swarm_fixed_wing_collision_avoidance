#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <collision_avoidance/selection/ManeuverActivationController.hpp>

namespace collision_avoidance::selection
{
// Diagnostic only. No votes or command changes are sent through this structure.
struct CpaGuardCheck
{
    std::uint64_t stamp{}, episode{}, revision{};
    double cpa_margin{std::numeric_limits<double>::infinity()};
    double transition_ad{std::numeric_limits<double>::infinity()};
    double selected_ad{std::numeric_limits<double>::quiet_NaN()};
    bool fresh{}, current_safe{}, cpa_clear{}, transition_safe{}, permitted{}, released{};
    enum class Input : unsigned {
        Complete, Execution, Nominal, Revision, PeerMode, PeerSetpoint,
        PeerState, PeerTrajectory, Geometry, Transition, OwnSetpoint
    };
    Input input{Input::Execution};
};

class CpaGuardReturn
{
public:
    using Vector = std::array<double,3>;
    using Budgets = std::array<double,kMaximumSelectionAircraft>;

    // Project interpretation of Wadley et al. IV.A. Use the future half-line,
    // not an arbitrary lookahead. Zero relative speed retains today's range.
    static double closest(const Vector &r, const Vector &v) noexcept
    {
        const double speed = std::hypot(v[0],v[1],v[2]);
        for (unsigned k=0;k<3;++k)
            if (!std::isfinite(r[k]) || !std::isfinite(v[k])) return NAN;
        if (!std::isfinite(speed)) return NAN;
        if (speed==0.) return std::hypot(r[0],r[1],r[2]);
        const Vector unit{v[0]/speed,v[1]/speed,v[2]/speed};
        const double along = r[0]*unit[0]+r[1]*unit[1]+r[2]*unit[2];
        if (!std::isfinite(along)) return NAN;
        const double t = std::min(0.,along);
        return std::hypot(r[0]-t*unit[0],r[1]-t*unit[1],r[2]-t*unit[2]);
    }
    void capture(std::uint64_t episode, const Budgets &entry) noexcept
    {
        episode_=episode;
        entry_=entry;
    }
    double margin(std::uint64_t episode, std::size_t peer,
                  const Vector &r, const Vector &v) const noexcept
    {
        if (!episode || episode!=episode_ || peer>=entry_.size()
            || !std::isfinite(entry_[peer]) || entry_[peer]<=0.) return NAN;
        return closest(r,v)-entry_[peer];
    }
    static bool fresh(std::uint64_t now, std::uint64_t stamp, std::uint64_t limit) noexcept
    {
        return stamp && stamp<=now && now-stamp<=limit;
    }
    static void decide(CpaGuardCheck &x, double margin) noexcept
    {
        x.cpa_clear=x.fresh && std::isfinite(x.cpa_margin) && x.cpa_margin>0.;
        const auto safe=[margin](double ad) {
            return std::isfinite(ad) && ad>0. && ad>=margin;
        };
        x.transition_safe=x.fresh && safe(x.transition_ad) && safe(x.selected_ad);
        x.permitted=x.current_safe && x.cpa_clear && x.transition_safe;
    }
private:
    std::uint64_t episode_{};
    Budgets entry_{};
};
} // namespace collision_avoidance::selection
