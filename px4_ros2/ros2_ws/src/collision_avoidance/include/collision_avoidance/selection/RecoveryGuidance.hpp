#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <collision_avoidance/estimation/trajectory_prediction/PredictTypes.hpp>

namespace collision_avoidance::selection
{
enum class RecoveryMode : std::uint8_t { Disabled, RollDamping, NearestAlignment };

// An aborted recovery must earn re-entry with a new round of peer
// execution reports. First entry, emergency fallback and normal release
// are never delayed by this check.
class RecoveryReentry
{
public:
    void reject(bool was_recovering) noexcept
    {
        pending_ = pending_ || was_recovering;
        first_clear_us_ = last_clear_us_ = 0;
    }

    bool allow(std::uint64_t now, std::uint64_t period,
               std::uint64_t oldest_report) noexcept
    {
        if (!pending_) return true;
        if (!first_clear_us_ || now < last_clear_us_ || now - last_clear_us_ > 2 * period) {
            first_clear_us_ = now;
        }
        last_clear_us_ = now;
        if (now - first_clear_us_ < period || oldest_report <= first_clear_us_) return false;
        *this = {};
        return true;
    }

private:
    bool pending_{};
    std::uint64_t first_clear_us_{};
    std::uint64_t last_clear_us_{};
};

// The maneuver latch remains available for immediate fallback. This separate
// state describes only the command actually handed to the setpoint publisher.
struct RecoveryGuidance
{
    using Input = estimation::PredictInput;
    using State = estimation::PredictState;
    std::uint64_t stamp_us{};
    float previous_roll{};
    Input input{};

    // Both laws share the same bank and slew limits and retain the speed
    // and altitude of the coordinated command. Angles are in radians.
    bool propose(RecoveryMode mode, const State & own, float target_course,
                 const Input & latch, std::uint64_t now, std::uint64_t period,
                 const estimation::PredictParams & limits, double gravity, Input & out) const
    {
        if (!now || !period || now < stamp_us || !std::isfinite(own.phi)
            || !std::isfinite(own.psi) || !std::isfinite(latch.a_lat_cmd)
            || !(gravity > 0.) || !(limits.phi_setpoint_rate_max > 0.)) return false;
        const bool continuing = stamp_us && now - stamp_us <= 2 * period;
        const double dt = (continuing ? now - stamp_us : period) * 1.e-6;
        const double prior = continuing ? input.a_lat_cmd : latch.a_lat_cmd;
        const double bank = std::atan2(prior, gravity);
        double reference = 0.;
        if (mode == RecoveryMode::NearestAlignment) {
            if (!std::isfinite(target_course) || !(own.V > 0.F)) return false;
            const double delta = target_course - own.psi;
            const double error = std::atan2(std::sin(delta), std::cos(delta));
            // Do not choose an arbitrary turn at exactly opposite headings.
            const double horizontal = std::sqrt(double(own.V)*own.V - double(own.h_dot)*own.h_dot);
            if (!std::isfinite(horizontal) || horizontal < 1.e-3) return false;
            if (std::abs(error) < 3.14159)
                reference = std::atan2(0.55 * horizontal * error, gravity);
        } else if (mode != RecoveryMode::RollDamping) {
            return false;
        }
        constexpr double max_bank = 0.4363323129985824; // 25 deg
        reference = std::clamp(reference, -max_bank, max_bank);
        const double rate = continuing && dt > 0.
            ? std::clamp((own.phi - previous_roll) / dt,
                    -double(limits.phi_rate_max), double(limits.phi_rate_max)) : 0.;
        const double target = std::clamp(reference + 0.35 * (reference - own.phi)
            - 0.12 * rate, -max_bank, max_bank);
        const double slew = dt * std::min(double(limits.phi_setpoint_rate_max), 1.0471975512);
        const double cmd = gravity * std::tan(std::clamp(target, bank - slew, bank + slew));
        out = latch;
        out.a_lat_cmd = static_cast<float>(std::clamp(cmd, -double(limits.a_lat_max),
                                                           double(limits.a_lat_max)));
        return std::isfinite(out.a_lat_cmd);
    }
};
}  // namespace collision_avoidance::selection
