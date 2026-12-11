#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <collision_avoidance/selection/DcpaTermination.hpp>

namespace collision_avoidance::selection
{

// Stage-1 and recovery guards use these common-NED measurements.
// Trajectory generation, covariance propagation and AD retain their EKF input.
struct DcpaOdometrySample
{
    int vehicle_id{};
    std::uint64_t sample_us{};
    std::array<float, 3> position{};
    std::array<float, 3> velocity{};
    std::uint8_t reset_counter{};
    bool ned{};
    std::array<float, 4> attitude_q{};  // PX4 body-to-NED, wxyz
};

class DcpaOdometry
{
public:
    void observe(const DcpaOdometrySample & sample) noexcept
    {
        if (sample.vehicle_id < 0 || std::size_t(sample.vehicle_id) >= tracks_.size()) return;
        auto & track = tracks_[sample.vehicle_id];
        if (!sample.sample_us || sample.sample_us <= track.latest_us) return;
        if (sample.reset_counter != track.reset_counter) {
            track = {};
            track.reset_counter = sample.reset_counter;
        }
        track.latest_us = sample.sample_us;
        track.samples[track.next] = sample;
        track.next = (track.next + 1) % track.samples.size();
    }

    const DcpaOdometrySample * at(std::size_t id, std::uint64_t now, std::uint64_t age) const noexcept
    {
        return id < tracks_.size() ? tracks_[id].at(now, age) : nullptr;
    }

    bool clear(const DcpaTermination & episode, std::size_t self, std::uint64_t now_us,
               std::uint64_t max_age_us) const noexcept
    {
        const auto affected = episode.affected();
        if (!affected || self >= tracks_.size()) return false;
        const auto * own = tracks_[self].at(now_us, max_age_us);
        if (!own) return false;
        for (std::size_t j = 0; j < tracks_.size(); ++j) {
            if (!(affected & (std::uint32_t{1} << j))) continue;
            const auto * peer = tracks_[j].at(now_us, max_age_us);
            if (!peer) return false;
            DcpaTermination::Vector r{}, v{};
            for (std::size_t k = 0; k < 3; ++k) {
                // Align the two observed vectors to the worker's existing
                // clock without mixing in either aircraft's maneuver intent.
                r[k] = positionAt(*peer, k, now_us) - positionAt(*own, k, now_us);
                v[k] = double(peer->velocity[k]) - own->velocity[k];
            }
            if (!episode.pairClear(j, now_us, std::min(own->sample_us, peer->sample_us),
                                   max_age_us, r, v)) return false;
        }
        return true;
    }

private:
    struct Track
    {
        // At 125 Hz cover the 100 ms window, including callbacks that arrive
        // before the corresponding belief tick. Never use a future sample.
        std::array<DcpaOdometrySample, 16> samples{};
        std::size_t next{};
        std::uint64_t latest_us{};
        std::uint8_t reset_counter{};

        const DcpaOdometrySample * at(std::uint64_t now, std::uint64_t age) const noexcept
        {
            for (std::size_t i = 0; i < samples.size(); ++i) {
                const auto & s = samples[(next + samples.size() - 1 - i) % samples.size()];
                if (s.sample_us > now) continue;
                if (!s.ned || !CpaGuardReturn::fresh(now, s.sample_us, age)) return nullptr;
                return &s;  // pairClear rejects non-finite relative vectors.
            }
            return nullptr;
        }
    };

    static double positionAt(const DcpaOdometrySample & s, std::size_t k,
                             std::uint64_t now) noexcept
    {
        return s.position[k] + double(s.velocity[k]) * ((now - s.sample_us) * 1.e-6);
    }
    std::array<Track, kMaximumSelectionAircraft> tracks_{};
};

}  // namespace collision_avoidance::selection
