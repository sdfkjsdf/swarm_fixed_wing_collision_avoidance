#include <collision_avoidance/formation/PeerTrack.hpp>

#include <algorithm>
#include <cmath>

namespace collision_avoidance::formation
{
using estimation::PoseVel;
namespace {
constexpr double seconds_per_us = 1e-6;
constexpr auto derivative_span_us = static_cast<std::uint64_t>(
    estimation::kTrajectoryIntentStepSeconds * 1e6);
// Horizontal load at our smallest nonzero bank candidate (15 degrees).
// Auto-ACAS describes low/high load but does not publish a numerical boundary.
constexpr float turning_acceleration = 2.6277f;

PoseVel motionOf(const estimation::PredictState & state)
{
    const double horizontal = std::sqrt(std::max(0.0F, state.V * state.V - state.h_dot * state.h_dot));
    return {{float(state.p_n), float(state.p_e), float(-state.h)},
            {float(horizontal * std::cos(state.psi)), float(horizontal * std::sin(state.psi)),
             float(-state.h_dot)}};
}

bool fresh(std::uint64_t sample, std::uint64_t time)
{
    return sample && sample <= time && time - sample < PeerTrack::lifetime_us;
}
}

bool PeerTrack::hasExecutionAfterOdometryAt(std::uint64_t time) const
{
    return has_command_ && intent_time_ > latest_.time && fresh(intent_time_, time);
}

void PeerTrack::observeOdometry(std::uint64_t time, const PoseVel & motion, std::uint8_t reset)
{
    if (!time || time <= latest_.time || !motion.pos.allFinite() || !motion.vel.allFinite()) return;
    if (latest_.time && (reset != reset_ || time - latest_.time >= lifetime_us)) {
        history_ = {};
        head_ = 0;
        latest_ = velocity_reference_ = {};
        reset_time_ = time;
        if (intent_time_ < time) has_command_ = has_path_ = false;
    }
    reset_ = reset;
    const auto previous = latest_;
    latest_ = {time, motion};
    if (!velocity_reference_.time) {
        velocity_reference_ = latest_;
    }
    const auto span = time - velocity_reference_.time;
    if (span <= 2 * derivative_span_us && previous.has_acceleration) {
        latest_.acceleration = previous.acceleration;
        latest_.has_acceleration = true;
    }
    if (span >= derivative_span_us) {
        latest_.has_acceleration = span <= 2 * derivative_span_us;
        if (latest_.has_acceleration) {
            latest_.acceleration = (motion.vel - velocity_reference_.motion.vel)
                / static_cast<float>(span * seconds_per_us);
        }
        velocity_reference_ = latest_;
    }
    history_[head_] = latest_;
    head_ = (head_ + 1) % history_.size();
}

void PeerTrack::observeIntent(const estimation::TrajectoryIntentPacket & p)
{
    if (!p.source_timestamp_us || p.source_timestamp_us < intent_time_
        || p.source_timestamp_us < reset_time_) return;
    if (p.source_timestamp_us != intent_time_) {
        intent_time_ = p.source_timestamp_us;
        intent_epoch_ = p.selection_epoch;
        const auto & s = p.initial_state;
        const auto & u = p.source_execution_input;
        source_ = {s[0],s[1],s[2],s[3],s[4],s[5],s[6],p.initial_roll_setpoint_rad};
        command_ = {u[0],u[1],u[2],u[3]};
        has_path_ = false;
        has_command_ = p.source_execution_input_available && u[0] > 0 && !std::isinf(u[1])
            && std::isfinite(u[0]) && std::isfinite(u[2]) && std::isfinite(u[3]) && s[3] > 0
            && std::all_of(s.begin(),s.end(),[](float v){ return std::isfinite(v); })
            && std::isfinite(p.initial_roll_setpoint_rad);
    }
    // All candidate packets in a batch share the source state and published
    // input. Only a curve for that same input describes the reported motion.
    if (!has_command_ || has_path_) return;
    const auto & a = p.candidate_input;
    const auto & b = p.source_execution_input;
    if (a[0] == b[0] && (a[1] == b[1] || (std::isnan(a[1]) && std::isnan(b[1])))
        && a[2] == b[2] && a[3] == b[3] && estimation::validateKeySamples(p.compressed_mean)) {
        path_.calculate_clamp_cubic_spline(p.compressed_mean);
        has_path_ = true;
    }
}

PeerTrack::Model PeerTrack::propagateObservation(const Observation & obs, double dt, PoseVel & out)
{
    const float t = static_cast<float>(dt);
    const auto & v = obs.motion.vel;
    out = obs.motion;
    out.pos += v * t;
    if (!obs.has_acceleration) return Model::Velocity;
    const float speed = v.norm();
    if (speed > 1.f) {
        const Eigen::Vector3f tangent = v / speed;
        const Eigen::Vector3f normal = obs.acceleration - tangent * tangent.dot(obs.acceleration);
        const float normal_accel = normal.norm();
        if (normal_accel >= turning_acceleration) {
            const float omega = normal_accel / speed;
            const float angle = omega * t;
            const Eigen::Vector3f inward = normal / normal_accel;
            const float half_sin = std::sin(.5f * angle);
            out.pos = obs.motion.pos + (speed / omega)
                * (tangent * std::sin(angle) + inward * (2.f * half_sin * half_sin));
            out.vel = speed * (tangent * std::cos(angle) + inward * std::sin(angle));
            return Model::Turn;
        }
    }
    out.pos += .5f * t * t * obs.acceleration;
    out.vel += t * obs.acceleration;
    return Model::Acceleration;
}

PeerTrack::Model PeerTrack::at(std::uint64_t time, const estimation::TrajectoryPredict & predictor,
                               PoseVel & motion, AlignedPeerState * aligned, std::uint64_t * source_us)
{
    if (aligned) *aligned = {};
    const Observation * observation = &latest_;
    for (std::size_t offset = 1; observation->time > time && offset <= history_.size(); ++offset)
        observation = &history_[(head_ + history_.size() - offset) % history_.size()];
    const auto & obs = *observation;
    const bool have_obs = fresh(obs.time, time);
    const bool have_command = has_command_ && fresh(intent_time_, time);
    if (source_us) *source_us = std::max(have_obs ? obs.time : 0, have_command ? intent_time_ : 0);
    if (!have_command) {
        if (!have_obs) return Model::Unavailable;
        return propagateObservation(obs, (time - obs.time) * seconds_per_us, motion);
    }

    const double age = (time - intent_time_) * seconds_per_us;
    const bool measured_since = have_obs && obs.time >= intent_time_;
    const double anchor = measured_since ? (obs.time - intent_time_) * seconds_per_us : 0.;
    auto state = source_;
    double integrated = 0.;
    auto executionAt = [&](double t) -> PoseVel {
        if (has_path_) return path_.reconstruct(static_cast<float>(t));
        while (integrated < t) {
            const double end = std::min(t, integrated + estimation::kTrajectoryIntentStepSeconds);
            state = predictor.stepRK4(state, command_, end - integrated);
            integrated = end;
        }
        return motionOf(state);
    };
    const auto at_anchor = executionAt(anchor);
    motion = executionAt(age);
    const bool adjacent_odom = have_obs && obs.time < intent_time_
        && intent_time_ - obs.time <= derivative_span_us;
    if (measured_since || adjacent_odom) {
        // For a source snapshot just after odometry, bridge the two measured
        // velocities before evaluating the remainder of the shared trajectory.
        auto measured = obs.motion;
        if (adjacent_odom) {
            const float gap = (intent_time_ - obs.time) * seconds_per_us;
            measured.pos += .5f * gap * (measured.vel + at_anchor.vel);
            measured.vel = at_anchor.vel;
        }
        // Correct the curve's origin and tangent with the fresher observation.
        const Eigen::Vector3f dv = measured.vel - at_anchor.vel;
        motion.pos += measured.pos - at_anchor.pos + dv * static_cast<float>(age - anchor);
        motion.vel += dv;
    }
    if (motion.pos.allFinite() && motion.vel.allFinite()) {
        if (aligned && time - intent_time_ <= 1'000'000 && motion.vel.head<2>().squaredNorm() > 0.F) {
            // The spline carries position/velocity only. Recover its roll state
            // under the held input, while retaining the measured origin/tangent.
            if (has_path_ && age > 0.) state = predictor.stepRK4(source_, command_, age);
            state.p_n = motion.pos.x();
            state.p_e = motion.pos.y();
            state.h = -motion.pos.z();
            state.V = motion.vel.norm();
            state.psi = std::atan2(motion.vel.y(), motion.vel.x());
            state.h_dot = -motion.vel.z();
            if (std::isfinite(state.V) && std::isfinite(state.phi) && std::isfinite(state.phi_setpoint))
                *aligned = {-1, intent_time_, intent_epoch_, time, command_, state};
        }
        return has_path_ ? Model::SharedTrajectory : Model::ExecutionInput;
    }
    if (source_us) *source_us = have_obs ? obs.time : 0;
    if (!have_obs) return Model::Unavailable;
    return propagateObservation(obs, (time - obs.time) * seconds_per_us, motion);
}
} // namespace collision_avoidance::formation
