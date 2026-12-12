#pragma once

#include <collision_avoidance/selection/RecoveryGuidance.hpp>
#include <collision_avoidance/selection/ManeuverCombinationEvaluator.hpp>

namespace collision_avoidance::selection
{
namespace paired_recovery
{
using Input = estimation::PredictInput;
using Intent = estimation::ReceivedTrajectoryIntent;
using Choices = std::array<Input, 3>;

using estimation::sameInput;

// Holds and partial steps retain the published longitudinal command.
// A reachable full handoff uses the actual nominal input, including speed.
inline Choices choices(const Input &published, const Input &nominal, std::uint64_t period,
                       const estimation::PredictParams &limits, double gravity)
{
    Choices result{published, published, published};
    const double bank = std::atan2(published.a_lat_cmd, gravity);
    const bool full = RecoveryGuidance::canReachNominal(published.a_lat_cmd, nominal.a_lat_cmd,
                                                       period, limits, gravity);
    const double requested = std::atan2(nominal.a_lat_cmd, gravity);
    double target = requested;
    if (!full) target = std::clamp(target, -RecoveryGuidance::max_bank, RecoveryGuidance::max_bank);
    // Aircraft already outside the recovery bank cap can hold while the
    // nominal target lies even farther out. Never step away from that target.
    if ((target - bank) * (requested - bank) < 0.) target = bank;
    const double travel = RecoveryGuidance::bankTravel(period, limits);
    const double delta = std::clamp(target - bank, -travel, travel);
    if (delta != 0.) {
        result[1].a_lat_cmd = gravity * std::tan(bank + delta / 2.);
        result[2].a_lat_cmd = gravity * std::tan(bank + delta);
    }
    if (full) result[2] = nominal;
    return result;
}

// Predict the promised input only through its expiry, then the present nominal
// command. Keep the AD evaluator's 0.1 s grid and propagate covariance across
// the exact switch inside its first interval.
inline bool oneStep(std::uint64_t now, std::uint64_t duration_us, const Intent &nominal,
                    const Input &first, const estimation::TrajectoryPredict &model,
                    const estimation::TrajectoryUncertainty &uncertainty,
                    const estimation::TrajectoryIntentSender &sender,
                    estimation::TrajectoryIntentReceiver &receiver, Intent &out)
{
    constexpr auto grid = static_cast<std::uint64_t>(estimation::kTrajectoryIntentStepSeconds * 1e6 + 0.5);
    if (!now || duration_us == 0 || duration_us > grid || now > UINT64_MAX - grid
        || nominal.source_timestamp_us != now) return false;
    if (sameInput(first, nominal.candidate_input)) {
        out = nominal;
        return true;
    }
    const auto &origin = nominal.cone.front();
    auto state = origin.mean;
    auto cov = origin.state_covariance;
    if (!uncertainty.compensateFusionHorizonDelay(model, first, duration_us * 1.e-6f, state, cov)
        || !uncertainty.compensateFusionHorizonDelay(model, nominal.candidate_input,
                (grid - duration_us) * 1.e-6f, state, cov)) return false;
    estimation::TrajectoryIntentPacket packet;
    if (!sender.buildForCandidateInput(now + grid, nominal.candidate_id, nominal.candidate_input,
            state, cov, packet, nominal.selection_epoch) || !receiver.receive(packet, out)) return false;
    for (std::size_t k = out.cone.size() - 1; k > 0; --k) {
        out.cone[k] = out.cone[k - 1];
        out.cone[k].time_offset_s = nominal.cone[k].time_offset_s;
        out.reconstructed_mean[k] = out.reconstructed_mean[k - 1];
    }
    out.cone.front() = origin;
    out.reconstructed_mean.front() = origin.mean;
    out.source_timestamp_us = now;
    // The next-tick DCPA and projected monitor consume the first control.
    out.candidate_input = first;
    out.candidate_input_revision = 0; // a local composite, never a wire library entry
    return true;
}

struct ChoicePair { int own{-1}, peer{-1}; double margin{-INFINITY}; };

template<class Margin>
ChoicePair select(Margin margin, double required)
{
    ChoicePair best;
    for (int i = 2; i >= 0; --i) for (int j = 2; j >= 0; --j) {
        if (i == 0 && j == 0) continue;
        const double ad = margin(i,j);
        if (!std::isfinite(ad) || ad <= 0. || ad < required) continue;
        const int gain = i+j;
        if (best.own < 0 || gain > best.own + best.peer
            || (gain == best.own + best.peer && ad > best.margin)) best = {i,j,ad};
    }
    return best;
}
} // namespace paired_recovery
} // namespace collision_avoidance::selection

namespace collision_avoidance::selection::paired_recovery
{
// One addressed offer or reply. A reply binds the responder to its selected
// input (or its emergency latch) for one future common evaluation frame.
struct Report
{
    std::uint64_t stamp{}, episode{}, peer_episode{}, request{}, start{};
    int peer{-1}, requester_choice{-1}, responder_choice{-1};
    Choices controls{};
    Input fallback{};
    bool grant() const { return requester_choice >= 0; }
};

inline bool validInput(const Input &u)
{
    return std::isfinite(u.V_cmd) && u.V_cmd > 0 && (std::isfinite(u.h_cmd) || std::isnan(u.h_cmd))
        && std::isfinite(u.h_dot_cmd) && std::isfinite(u.a_lat_cmd);
}

inline bool valid(const Report &r, std::uint64_t period)
{
    if (!period || period > UINT64_MAX/4 || !r.request || r.request > UINT64_MAX - 4*period
        || r.request % period != 0 || r.stamp % period != 0
        || r.start != r.request + 3*period || r.stamp < r.request || r.stamp >= r.start
        || !r.episode || !r.peer_episode || r.episode > r.stamp || r.peer_episode > r.stamp
        || !validInput(r.fallback) || !std::all_of(r.controls.begin(),r.controls.end(),validInput)) return false;
    if (!r.grant()) return r.requester_choice == -1 && r.responder_choice == -1 && r.request == r.stamp;
    return r.requester_choice < 3 && r.responder_choice >= 0 && r.responder_choice < 3;
}

inline bool matches(const Report &offer, const Report &grant)
{
    return offer.request && !offer.grant() && grant.grant() && offer.request == grant.request
        && offer.start == grant.start && offer.episode == grant.peer_episode && offer.peer_episode == grant.episode;
}
}
