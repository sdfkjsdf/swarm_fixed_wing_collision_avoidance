#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <collision_avoidance/estimation/trajectory_prediction/PredictTypes.hpp>

namespace collision_avoidance::selection
{
enum class RecoveryMode : std::uint8_t {
    Disabled, RollDamping, NearestAlignment, NominalStep, ReachableBankFive, FullInputFive
};

constexpr bool usesNominalTarget(RecoveryMode mode) noexcept
{
    return mode == RecoveryMode::NominalStep || mode == RecoveryMode::ReachableBankFive
        || mode == RecoveryMode::FullInputFive;
}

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
    // A hold cannot refresh the age of the last complete return evaluation.
    std::uint64_t evaluated_us{};

    bool sameLongitudinal(const Input & latch) const noexcept
    {
        return input.V_cmd == latch.V_cmd && input.h_dot_cmd == latch.h_dot_cmd
            && (input.h_cmd == latch.h_cmd || (std::isnan(input.h_cmd) && std::isnan(latch.h_cmd)));
    }

    bool mayRecheckHold(const Input & latch, std::uint64_t now, std::uint64_t period) const noexcept
    {
        return period && stamp_us && evaluated_us && evaluated_us <= stamp_us
            && now >= stamp_us && now - evaluated_us <= 2 * period && sameLongitudinal(latch);
    }

    static constexpr double max_bank = 0.4363323129985824; // 25 deg
    static constexpr double max_slew = 1.0471975512; // 60 deg/s

    static double bankTravel(std::uint64_t elapsed_us, const estimation::PredictParams &limits)
    {
        return elapsed_us * 1.e-6 * std::min(double(limits.phi_setpoint_rate_max), max_slew);
    }

    static bool canReachNominal(float published, float nominal, std::uint64_t period,
                                const estimation::PredictParams &limits, double gravity)
    {
        if (!std::isfinite(published) || !std::isfinite(nominal) || !period
            || !std::isfinite(gravity) || gravity <= 0.
            || !std::isfinite(limits.phi_setpoint_rate_max) || limits.phi_setpoint_rate_max <= 0.F
            || !std::isfinite(limits.a_lat_max) || limits.a_lat_max <= 0.F) return false;
        const double delta = std::atan2(double(nominal), gravity) - std::atan2(double(published), gravity);
        return std::abs(nominal) <= std::nextafter(limits.a_lat_max, std::numeric_limits<float>::infinity())
            && std::abs(delta) <= bankTravel(period, limits) + std::numeric_limits<float>::epsilon();
    }

    // Move the commanded bank toward the current nominal lateral command.
    // Only a continuing Recovery may hold its previous command, and only
    // after a new forecast with the very same inputs used for the step.
    template<class Certify>
    bool stepTowardNominal(const Input & latch, float nominal_acceleration,
                           std::uint64_t now, std::uint64_t period,
                           const estimation::PredictParams & limits, double gravity,
                           Certify && certify, Input & out, RecoveryMode mode = RecoveryMode::NominalStep,
                           const Input * published_transition_input = nullptr) const
    {
        if (!usesNominalTarget(mode) || !now || !period || now < stamp_us || !std::isfinite(nominal_acceleration)
            || !std::isfinite(latch.a_lat_cmd) || !std::isfinite(gravity) || gravity <= 0.
            || !std::isfinite(limits.phi_setpoint_rate_max) || limits.phi_setpoint_rate_max <= 0.F
            || !std::isfinite(limits.a_lat_max) || limits.a_lat_max <= 0.F) return false;
        if (stamp_us && now - stamp_us > 2 * period) return false;
        // The discrete turn table and predictor can round the same maximum
        // bank to adjacent floats. Start from the actuator-limited command.
        const double prior = published_transition_input
            ? std::clamp(published_transition_input->a_lat_cmd, -limits.a_lat_max, limits.a_lat_max)
            : (stamp_us ? input.a_lat_cmd : std::clamp(latch.a_lat_cmd, -limits.a_lat_max, limits.a_lat_max));
        if (!std::isfinite(prior) || std::abs(prior) > limits.a_lat_max) return false;
        const auto elapsed = stamp_us ? std::min(now - stamp_us, period) : period;
        const double slew = bankTravel(elapsed, limits);
        const double bank = std::atan2(prior, gravity);
        // Once the full nominal command passes the return checks, approach its
        // aircraft-limited bank with the same slew. Ordinary recovery retains its 25 degree cap.
        const double bank_limit = published_transition_input ? std::atan2(double(limits.a_lat_max), gravity) : max_bank;
        const double target = std::clamp(std::atan2(double(nominal_acceleration), gravity), -bank_limit, bank_limit);
        const double reachable_bank = std::clamp(target, bank - slew, bank + slew);
        const double limit = limits.a_lat_max;
        const double target_input = std::clamp(double(nominal_acceleration), -limit, limit);
        const int parts = mode == RecoveryMode::NominalStep ? 1 : 5;
        Input step = latch;
        float last_checked = std::numeric_limits<float>::quiet_NaN();
        for (int i = parts; i > 0; --i) {
            const double fraction = static_cast<double>(i) / parts;
            // A full-input candidate is the requested setpoint. The trajectory
            // predictor models its roll setpoint slew and the aircraft response.
            const double accel = mode == RecoveryMode::FullInputFive
                ? (elapsed ? prior + fraction * (target_input - prior) : prior)
                : gravity * std::tan((i == parts ? reachable_bank : bank + fraction * (reachable_bank - bank)));
            step.a_lat_cmd = static_cast<float>(std::clamp(accel, -limit, limit));
            if (step.a_lat_cmd == last_checked) continue;
            last_checked = step.a_lat_cmd;
            if (certify(step)) {
                out = step;
                return true;
            }
        }
        // Never bring back a command from a different longitudinal setpoint.
        if (published_transition_input && input.a_lat_cmd != published_transition_input->a_lat_cmd) return false;
        if (!stamp_us || last_checked == input.a_lat_cmd || !sameLongitudinal(latch)
            || !certify(input)) return false;
        out = input;
        return true;
    }

    // PD laws retain the speed and altitude of the coordinated command.
    // Angles are in radians.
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
        reference = std::clamp(reference, -max_bank, max_bank);
        const double rate = continuing && dt > 0.
            ? std::clamp((own.phi - previous_roll) / dt,
                    -double(limits.phi_rate_max), double(limits.phi_rate_max)) : 0.;
        const double target = std::clamp(reference + 0.35 * (reference - own.phi)
            - 0.12 * rate, -max_bank, max_bank);
        const double slew = dt * std::min(double(limits.phi_setpoint_rate_max), max_slew);
        const double cmd = gravity * std::tan(std::clamp(target, bank - slew, bank + slew));
        out = latch;
        out.a_lat_cmd = static_cast<float>(std::clamp(cmd, -double(limits.a_lat_max),
                                                           double(limits.a_lat_max)));
        return std::isfinite(out.a_lat_cmd);
    }
};
}  // namespace collision_avoidance::selection
