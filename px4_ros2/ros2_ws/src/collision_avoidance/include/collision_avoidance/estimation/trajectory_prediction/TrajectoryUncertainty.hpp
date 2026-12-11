#pragma once

#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryPredict.hpp>
#include <collision_avoidance/estimation/trajectory_prediction/UncertaintyTypes.hpp>

namespace collision_avoidance::estimation
{

PredictState predictStateFromNed(
    const std::array<float, 4> & q,
    const std::array<float, 3> & velocity,
    const std::array<float, 3> & position);

class TrajectoryUncertainty
{
public:
    explicit TrajectoryUncertainty(const UncertaintyParams & params = {});

    bool initializeFromEstimatorBelief(
        const EstimatorTrajectoryBelief & belief,
        PredictState & state,
        PredictStateCovariance & covariance) const;

    bool compensateFusionHorizonDelay(
        const TrajectoryPredict & predictor,
        const PredictInput & input,
        float delay_s,
        PredictState & state,
        PredictStateCovariance & covariance) const;

    bool propagate(
        const TrajectoryPredict & predictor,
        const PredictState & initial_state,
        const PredictStateCovariance & initial_covariance,
        const PredictionInputTrajectory & inputs,
        float dt,
        TrajectoryCone & cone) const;

    bool propagateAlongMean(
        const TrajectoryPredict & predictor,
        const PredictionMeanTrajectory & mean_trajectory,
        const PredictStateCovariance & initial_covariance,
        const PredictionInputTrajectory & inputs,
        float dt,
        TrajectoryCone & cone) const;

    // Use when a tracker has already supplied the mean at the end of dt.
    bool propagateCovarianceOneStep(
        const TrajectoryPredict & predictor,
        const PredictInput & input,
        float dt,
        const PredictState & linearization_state,
        PredictStateCovariance & covariance) const;

    static bool covarianceIsFiniteAndPsd(
        const PredictStateCovariance & covariance,
        float tolerance = 1.0e-8F);

private:
    bool propagateOneStep(
        const TrajectoryPredict & predictor,
        const PredictInput & input,
        float dt,
        PredictState & state,
        PredictStateCovariance & covariance) const;

    UncertaintyParams m_params;
};

}  // namespace collision_avoidance::estimation
