#pragma once

#include <array>
#include <cstddef>

#include <collision_avoidance/estimation/trajectory_prediction/PredictTypes.hpp>

namespace collision_avoidance::estimation
{

inline constexpr std::size_t kPredictStateDimension = 7;
inline constexpr std::size_t kEstimatorBeliefDimension = 9;
inline constexpr std::size_t kTrajectoryPointCount = 46;
inline constexpr std::size_t kTrajectoryIntervalCount = kTrajectoryPointCount - 1;

using PredictStateCovariance =
    std::array<float, kPredictStateDimension * kPredictStateDimension>;
using EstimatorBeliefCovariance =
    std::array<float, kEstimatorBeliefDimension * kEstimatorBeliefDimension>;
using PositionCovariance = std::array<float, 9>;
using PredictionInputTrajectory =
    std::array<PredictInput, kTrajectoryIntervalCount>;
using PredictionMeanTrajectory =
    std::array<PredictState, kTrajectoryPointCount>;

struct EstimatorTrajectoryBelief
{
    std::array<float, 4> attitude_q{};
    std::array<float, 3> velocity_ned{};
    std::array<float, 3> position_ned{};
    EstimatorBeliefCovariance covariance{};
};

struct TrajectoryConePoint
{
    float time_offset_s{0.0F};
    PredictState mean{};
    PredictStateCovariance state_covariance{};
    PositionCovariance position_covariance_ned{};
};

using TrajectoryCone = std::array<TrajectoryConePoint, kTrajectoryPointCount>;

struct UncertaintyParams
{
    // Continuous-time diagonal process-noise spectral density in predictor-state order.
    std::array<float, kPredictStateDimension> process_noise_diagonal{
        0.25F, 0.25F, 0.25F, 0.04F, 0.001F, 0.04F, 0.001F};

    std::array<float, kPredictStateDimension> finite_difference_step{
        1.0e-2F, 1.0e-2F, 1.0e-2F, 1.0e-2F, 1.0e-3F, 1.0e-2F, 1.0e-3F};

    float covariance_diagonal_floor{1.0e-10F};
};

}  // namespace collision_avoidance::estimation
