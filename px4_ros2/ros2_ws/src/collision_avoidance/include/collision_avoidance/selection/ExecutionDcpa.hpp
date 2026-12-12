#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <Eigen/Core>
#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryIntent.hpp>
#include <collision_avoidance/selection/DcpaOdometry.hpp>

namespace collision_avoidance::selection
{

inline bool predictHeldPath(const DcpaOdometrySample & sample, std::uint64_t now,
    const estimation::PredictInput & input, float roll_setpoint,
    const estimation::TrajectoryPredict & predictor, estimation::PredictionMeanTrajectory & path)
{
    auto q = sample.attitude_q;
    const float norm_sq = std::inner_product(q.begin(), q.end(), q.begin(), 0.0F);
    const auto finite = [](float v) { return std::isfinite(v); };
    if (!sample.ned || !sample.sample_us || sample.sample_us > now || !std::isfinite(norm_sq)
        || std::abs(norm_sq - 1.F) > 0.02F || !finite(roll_setpoint)
        || !std::all_of(sample.position.begin(), sample.position.end(), finite)
        || !std::all_of(sample.velocity.begin(), sample.velocity.end(), finite)
        || std::hypot(sample.velocity[0], sample.velocity[1]) < 1.e-3F) return false;

    const float norm = std::sqrt(norm_sq);
    for (float & v : q) v /= norm;
    auto state = estimation::predictStateFromNed(q, sample.velocity, sample.position);
    // Bring the measured position to the common tick as for the odometry CPA.
    // The held command and its slew-limited roll setpoint start at that tick.
    const double age = (now - sample.sample_us) * 1.e-6;
    state.p_n += age * sample.velocity[0];
    state.p_e += age * sample.velocity[1];
    state.h -= age * sample.velocity[2];
    state.phi_setpoint = roll_setpoint;
    predictor.predict(state, input, estimation::kTrajectoryIntentStepSeconds, path);
    return true;
}

inline double minimumExecutionSeparation(const estimation::PredictionMeanTrajectory & own,
                                         const estimation::PredictionMeanTrajectory & peer)
{
    double minimum_sq = std::numeric_limits<double>::infinity();
    Eigen::Vector3d previous;
    for (std::size_t k = 0; k < own.size(); ++k) {
        const Eigen::Vector3d relative{double(peer[k].p_n) - own[k].p_n,
            double(peer[k].p_e) - own[k].p_e, double(peer[k].h) - own[k].h};
        if (!relative.allFinite()) return std::numeric_limits<double>::quiet_NaN();
        if (k > 0) {
            const Eigen::Vector3d delta = relative - previous;
            const double length_sq = delta.squaredNorm();
            const double fraction = length_sq > 0.
                ? std::clamp(-previous.dot(delta) / length_sq, 0., 1.) : 0.;
            minimum_sq = std::min(minimum_sq, (previous + fraction * delta).squaredNorm());
        }
        previous = relative;
    }
    return std::sqrt(minimum_sq);
}

// Only qualify a reversal of an already executing maneuver when the proposed
// joint plan itself failed the normal separation test. Equal minima can occur
// at the shared initial point, even if the two paths subsequently diverge.
inline bool preservesSeparationFloor(double held, double proposed, double floor_m)
{
    return std::isfinite(held) && std::isfinite(proposed)
        && (proposed > floor_m || proposed >= held);
}

}  // namespace collision_avoidance::selection
