#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryUncertainty.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace collision_avoidance::estimation
{
namespace
{

constexpr std::size_t kX = kPredictStateDimension;
constexpr std::size_t kZ = kEstimatorBeliefDimension;

float wrapAngle(float angle)
{
    return std::remainder(angle, 2.0F * static_cast<float>(M_PI));
}

std::array<float, kX> toArray(const PredictState & state)
{
    return {state.p_n, state.p_e, state.h, state.V,
            state.psi, state.h_dot, state.phi};
}

PredictState fromArray(const std::array<float, kX> & value)
{
    return {value[0], value[1], value[2], value[3],
            value[4], value[5], value[6]};
}

std::array<float, 4> quaternionMultiply(
    const std::array<float, 4> & lhs,
    const std::array<float, 4> & rhs)
{
    return {
        lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3],
        lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2],
        lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1],
        lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1] + lhs[3] * rhs[0]};
}

std::array<float, 4> applyAttitudeError(
    const std::array<float, 4> & quaternion,
    std::size_t axis,
    float angle)
{
    std::array<float, 4> delta{std::cos(0.5F * angle), 0.0F, 0.0F, 0.0F};
    delta[axis + 1] = std::sin(0.5F * angle);
    auto result = quaternionMultiply(delta, quaternion);
    const float norm = std::sqrt(result[0] * result[0] + result[1] * result[1]
                                + result[2] * result[2] + result[3] * result[3]);
    for (float & value : result) {
        value /= norm;
    }
    return result;
}

PredictState beliefMeanToPredictState(
    const std::array<float, 4> & q,
    const std::array<float, 3> & velocity,
    const std::array<float, 3> & position)
{
    const float speed = std::sqrt(
        velocity[0] * velocity[0] + velocity[1] * velocity[1]
        + velocity[2] * velocity[2]);
    const float roll = std::atan2(
        2.0F * (q[0] * q[1] + q[2] * q[3]),
        1.0F - 2.0F * (q[1] * q[1] + q[2] * q[2]));

    return {
        position[0], position[1], -position[2], speed,
        std::atan2(velocity[1], velocity[0]), -velocity[2], roll};
}

bool finiteState(const PredictState & state)
{
    const auto value = toArray(state);
    return std::all_of(value.begin(), value.end(), [](float v) { return std::isfinite(v); });
}

void symmetrizeAndFloor(PredictStateCovariance & covariance, float floor)
{
    for (std::size_t row = 0; row < kX; ++row) {
        for (std::size_t column = row + 1; column < kX; ++column) {
            const float average = 0.5F * (
                covariance[row * kX + column] + covariance[column * kX + row]);
            covariance[row * kX + column] = average;
            covariance[column * kX + row] = average;
        }
        covariance[row * kX + row] =
            std::max(covariance[row * kX + row], floor);
    }
}

PositionCovariance positionCovarianceNed(const PredictStateCovariance & covariance)
{
    PositionCovariance result{};
    constexpr std::array<float, 3> sign{1.0F, 1.0F, -1.0F};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            result[row * 3 + column] =
                sign[row] * covariance[row * kX + column] * sign[column];
        }
    }
    return result;
}

// Evaluate T P T^T as (T P) T^T. Fixed-size scratch storage avoids allocation;
// retain every cross-covariance, including the rectangular EKF transform.
template<std::size_t Rows, std::size_t Columns>
std::array<float, Rows * Rows> transformCovariance(
    const std::array<float, Rows * Columns> & transform,
    const std::array<float, Columns * Columns> & covariance)
{
    std::array<float, Rows * Columns> intermediate{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            for (std::size_t k = 0; k < Columns; ++k) {
                intermediate[row * Columns + column] +=
                    transform[row * Columns + k]
                    * covariance[k * Columns + column];
            }
        }
    }
    std::array<float, Rows * Rows> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Rows; ++column) {
            for (std::size_t k = 0; k < Columns; ++k) {
                result[row * Rows + column] +=
                    intermediate[row * Columns + k]
                    * transform[column * Columns + k];
            }
        }
    }
    return result;
}

}  // namespace

TrajectoryUncertainty::TrajectoryUncertainty(const UncertaintyParams & params)
: m_params(params)
{
}

bool TrajectoryUncertainty::initializeFromEstimatorBelief(
    const EstimatorTrajectoryBelief & belief,
    PredictState & state,
    PredictStateCovariance & covariance) const
{
    state = beliefMeanToPredictState(
        belief.attitude_q, belief.velocity_ned, belief.position_ned);
    if (!finiteState(state)) {
        return false;
    }

    std::array<float, kX * kZ> jacobian{};
    // Position maps exactly from NED to north/east/altitude, even far from home.
    jacobian[0 * kZ + 6] = 1.0F;
    jacobian[1 * kZ + 7] = 1.0F;
    jacobian[2 * kZ + 8] = -1.0F;
    jacobian[5 * kZ + 5] = -1.0F;
    const auto & velocity = belief.velocity_ned;
    const float horizontal_squared = velocity[0] * velocity[0] + velocity[1] * velocity[1];
    // Retain the one-sided estimator velocity probes, including at hover.
    // Rationalizing the speed difference avoids subtracting nearly equal speeds.
    constexpr float velocity_step = 1.0e-3F;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        auto v = velocity;
        v[axis] += velocity_step;
        const float speed = std::hypot(v[0], v[1], v[2]);
        jacobian[3 * kZ + 3 + axis] = (2.0F * velocity[axis] + velocity_step)
            / (speed + state.V);
    }
    for (std::size_t axis = 0; axis < 2; ++axis) {
        auto v = velocity;
        v[axis] += velocity_step;
        // atan2(cross,dot) gives the course change directly. At zero horizontal
        // speed use the estimator's atan2 convention for the undefined course.
        const float cross = (axis == 0 ? -velocity[1] : velocity[0]) * velocity_step;
        const float dot = horizontal_squared + velocity[axis] * velocity_step;
        const float angle = (horizontal_squared == 0.0F || (v[0] == 0.0F && v[1] == 0.0F))
            ? wrapAngle(std::atan2(v[1], v[0]) - state.psi) : std::atan2(cross, dot);
        jacobian[4 * kZ + 3 + axis] = angle / velocity_step;
    }
    constexpr float angle_step = 1.0e-3F;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const auto roll = [&](float step) {
            return beliefMeanToPredictState(
                applyAttitudeError(belief.attitude_q, axis, step), velocity, belief.position_ned).phi;
        };
        jacobian[6 * kZ + axis] = wrapAngle(roll(angle_step) - roll(-angle_step))
            / (2.0F * angle_step);
    }

    covariance = transformCovariance<kX, kZ>(jacobian, belief.covariance);

    symmetrizeAndFloor(covariance, m_params.covariance_diagonal_floor);
    return covarianceIsFiniteAndPsd(covariance);
}

bool TrajectoryUncertainty::propagateOneStep(
    const TrajectoryPredict & predictor,
    const PredictInput & input,
    float dt,
    PredictState & state,
    PredictStateCovariance & covariance) const
{
    if (!(dt > 0.0F) || !finiteState(state)) {
        return false;
    }

    const PredictState next = predictor.stepRK4(state, input, dt);
    if (!propagateCovarianceOneStep(
            predictor, input, dt, state, covariance)) {
        return false;
    }
    state = next;
    return finiteState(state);
}

bool TrajectoryUncertainty::propagateCovarianceOneStep(
    const TrajectoryPredict & predictor,
    const PredictInput & input,
    float dt,
    const PredictState & linearization_state,
    PredictStateCovariance & covariance) const
{
    if (!(dt > 0.0F) || !finiteState(linearization_state)
        || !covarianceIsFiniteAndPsd(covariance)) {
        return false;
    }

    // The dynamics depend on altitude error and are invariant to a shift of
    // origin. Differentiate locally to preserve small displacements in float32.
    PredictState local = linearization_state;
    local.p_n = local.p_e = local.h = 0.0F;
    local.phi_setpoint = std::isfinite(local.phi_setpoint) ? local.phi_setpoint : local.phi;
    PredictInput local_input = input;
    local_input.h_cmd -= linearization_state.h;
    const auto next_array = toArray(predictor.stepRK4(local, local_input, dt));
    const auto state_array = toArray(local);
    std::array<float, kX * kX> transition{};
    transition[0 * kX + 0] = 1.0F;
    transition[1 * kX + 1] = 1.0F;
    for (std::size_t column = 2; column < kX; ++column) {
        auto perturbed_array = state_array;
        perturbed_array[column] += m_params.finite_difference_step[column];
        const float step = perturbed_array[column] - state_array[column];
        auto perturbed_state = fromArray(perturbed_array);
        perturbed_state.phi_setpoint = local.phi_setpoint;
        const auto perturbed_next = toArray(
            predictor.stepRK4(perturbed_state, local_input, dt));
        for (std::size_t row = 0; row < kX; ++row) {
            float delta = perturbed_next[row] - next_array[row];
            if (row == 4 || row == 6) {
                delta = wrapAngle(delta);
            }
            transition[row * kX + column] = delta / step;
        }
    }

    auto propagated = transformCovariance<kX, kX>(transition, covariance);
    for (std::size_t row = 0; row < kX; ++row) {
        propagated[row * kX + row] +=
            m_params.process_noise_diagonal[row] * dt;
    }

    symmetrizeAndFloor(propagated, m_params.covariance_diagonal_floor);
    covariance = propagated;
    return covarianceIsFiniteAndPsd(covariance);
}

bool TrajectoryUncertainty::compensateFusionHorizonDelay(
    const TrajectoryPredict & predictor,
    const PredictInput & input,
    float delay_s,
    PredictState & state,
    PredictStateCovariance & covariance) const
{
    if (!std::isfinite(delay_s) || delay_s < 0.0F || delay_s > 1.0F) {
        return false;
    }
    if (delay_s < 1.0e-6F) {
        return true;
    }
    return propagateOneStep(predictor, input, delay_s, state, covariance);
}

bool TrajectoryUncertainty::propagate(
    const TrajectoryPredict & predictor,
    const PredictState & initial_state,
    const PredictStateCovariance & initial_covariance,
    const PredictionInputTrajectory & inputs,
    float dt,
    TrajectoryCone & cone) const
{
    PredictState state = initial_state;
    PredictStateCovariance covariance = initial_covariance;
    if (!finiteState(state) || !covarianceIsFiniteAndPsd(covariance)) {
        return false;
    }

    cone[0] = {0.0F, state, covariance, positionCovarianceNed(covariance)};
    for (std::size_t index = 0; index < kTrajectoryIntervalCount; ++index) {
        if (!propagateOneStep(predictor, inputs[index], dt, state, covariance)) {
            return false;
        }
        cone[index + 1] = {
            static_cast<float>(index + 1) * dt,
            state,
            covariance,
            positionCovarianceNed(covariance)};
    }
    return true;
}

bool TrajectoryUncertainty::propagateAlongMean(
    const TrajectoryPredict & predictor,
    const PredictionMeanTrajectory & mean_trajectory,
    const PredictStateCovariance & initial_covariance,
    const PredictionInputTrajectory & inputs,
    float dt,
    TrajectoryCone & cone) const
{
    PredictStateCovariance covariance = initial_covariance;
    if (!(dt > 0.0F) || !finiteState(mean_trajectory.front())
        || !covarianceIsFiniteAndPsd(covariance)) {
        return false;
    }

    cone[0] = {
        0.0F,
        mean_trajectory[0],
        covariance,
        positionCovarianceNed(covariance)};
    for (std::size_t index = 0; index < kTrajectoryIntervalCount; ++index) {
        const PredictState & current_mean = mean_trajectory[index];
        const PredictState & next_mean = mean_trajectory[index + 1];
        if (!finiteState(current_mean) || !finiteState(next_mean)) {
            return false;
        }
        if (!propagateCovarianceOneStep(
                predictor,
                inputs[index],
                dt,
                current_mean,
                covariance)) {
            return false;
        }
        cone[index + 1] = {
            static_cast<float>(index + 1) * dt,
            next_mean,
            covariance,
            positionCovarianceNed(covariance)};
    }
    return true;
}

bool TrajectoryUncertainty::covarianceIsFiniteAndPsd(
    const PredictStateCovariance & covariance,
    float tolerance)
{
    std::array<float, kX * kX> lower{};
    for (std::size_t row = 0; row < kX; ++row) {
        for (std::size_t column = 0; column <= row; ++column) {
            const float symmetric_value = 0.5F * (
                covariance[row * kX + column] + covariance[column * kX + row]);
            if (!std::isfinite(symmetric_value)) {
                return false;
            }
            float sum = symmetric_value;
            for (std::size_t k = 0; k < column; ++k) {
                sum -= lower[row * kX + k] * lower[column * kX + k];
            }
            if (row == column) {
                if (sum < -tolerance) {
                    return false;
                }
                lower[row * kX + column] = std::sqrt(std::max(sum, tolerance));
            } else {
                lower[row * kX + column] = sum / lower[column * kX + column];
            }
        }
    }
    return true;
}

}  // namespace collision_avoidance::estimation
