#pragma once

#include <array>
#include <cmath>
#include <cstring>

#include <collision_avoidance/formation/PeerTrack.hpp>

namespace collision_avoidance::selection
{
// One per peer, owned by the selection thread. The live monitor, nominal
// return and Recovery use the same immutable inputs for one activation pass.
// The frozen consensus library must remain independent of local odometry.
class PeerExecutionState
{
public:
    void observe(const formation::AlignedPeerState & sample) noexcept
    {
        if (!sample.source_us || sample.aligned_us < sample.source_us
            || sample.aligned_us - sample.source_us > 1'000'000) return;
        history_[next_] = sample;
        next_ = (next_ + 1) % history_.size();
        cached_ = nullptr;
    }

    void beginPass() noexcept { cached_ = nullptr; }

    bool resolve(const estimation::ReceivedTrajectoryIntent & source, std::uint64_t now,
        const estimation::TrajectoryIntentReceiver & receiver,
        const estimation::TrajectoryPredict & predictor,
        const estimation::TrajectoryUncertainty & uncertainty,
        estimation::PredictState & state, estimation::PredictStateCovariance & covariance)
    {
        // References remain stable only within this owner-thread pass.
        if (cached_ == &source && source_us_ == source.source_timestamp_us && now_ == now) {
            ++hits;
        } else {
            cached_ = &source;
            source_us_ = source.source_timestamp_us;
            now_ = now;
            const auto * sample = matchingSample(source, now);
            if (sample) {
                ++shared;
                state_ = sample->state;
                covariance_ = source.cone.front().state_covariance;
                const auto & input = source.source_execution_input;
                // Formation already integrated the mean to aligned_us. Only P
                // needs that interval. Advance both through any remaining gap.
                valid_ = (sample->aligned_us == source_us_
                    || uncertainty.propagateCovarianceOneStep(predictor, input,
                        (sample->aligned_us - source_us_) * 1.e-6F,
                        source.cone.front().mean, covariance_))
                    && uncertainty.compensateFusionHorizonDelay(predictor, input,
                        (now - sample->aligned_us) * 1.e-6F, state_, covariance_);
            } else {
                ++independent;
                valid_ = receiver.executionStateAt(source, now, state_, covariance_);
            }
        }
        if (!valid_) return false;
        state = state_;
        covariance = covariance_;
        return true;
    }

    std::uint64_t shared{}, independent{}, hits{};

private:
    const formation::AlignedPeerState * matchingSample(
        const estimation::ReceivedTrajectoryIntent & source, std::uint64_t now) const noexcept
    {
        if (!source.source_execution_input_available || now < source.source_timestamp_us
            || now - source.source_timestamp_us > 1'000'000) return nullptr;
        const formation::AlignedPeerState * best = nullptr;
        for (const auto & s : history_) {
            if (!s.source_us || s.epoch != source.selection_epoch
                || s.source_us != source.source_timestamp_us || s.aligned_us > now
                || (best && best->aligned_us >= s.aligned_us)) continue;
            // An unused altitude setpoint may be NaN.
            if (std::memcmp(&s.held, &source.source_execution_input, sizeof(s.held)) == 0)
                best = &s;
        }
        return best;
    }

    std::array<formation::AlignedPeerState, 16> history_{};
    std::size_t next_{};
    const estimation::ReceivedTrajectoryIntent * cached_{};
    std::uint64_t now_{}, source_us_{};
    estimation::PredictState state_{};
    estimation::PredictStateCovariance covariance_{};
    bool valid_{};
};
}  // namespace collision_avoidance::selection
