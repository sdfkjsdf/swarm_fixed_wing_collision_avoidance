#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryIntent.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace collision_avoidance::estimation
{
namespace
{

constexpr std::array<float, kManeuverCandidateCount> kCandidateRollDegrees{
    -50.0F, -30.0F, -15.0F, 0.0F, 15.0F, 30.0F, 50.0F};

constexpr float kPredictionStepSeconds = static_cast<float>(kTrajectoryIntentStepSeconds);

bool finiteState(const PredictState & state) noexcept
{
    return std::isfinite(state.p_n) && std::isfinite(state.p_e)
        && std::isfinite(state.h) && std::isfinite(state.V)
        && std::isfinite(state.psi) && std::isfinite(state.h_dot)
        && std::isfinite(state.phi);
}

bool usableInput(const PredictInput & input) noexcept
{
    return std::isfinite(input.V_cmd)
        && (std::isfinite(input.h_cmd) || std::isnan(input.h_cmd))
        && std::isfinite(input.h_dot_cmd)
        && std::isfinite(input.a_lat_cmd);
}

std::array<float, kTrajectoryIntentInputDimension> encodeInput(
    const PredictInput & input) noexcept
{
    return {
        input.V_cmd,
        input.h_cmd,
        input.h_dot_cmd,
        input.a_lat_cmd};
}

PredictInput decodeInput(
    const std::array<float, kTrajectoryIntentInputDimension> & input) noexcept
{
    return {input[0], input[1], input[2], input[3]};
}

std::uint64_t inputRevision(
    std::uint8_t candidate_id,
    const std::array<float, kTrajectoryIntentInputDimension> & input) noexcept
{
    constexpr std::uint64_t offset_basis = 14695981039346656037ULL;
    constexpr std::uint64_t prime = 1099511628211ULL;
    std::uint64_t revision = offset_basis;
    const auto mixByte = [&revision](std::uint8_t byte) {
        revision ^= byte;
        revision *= prime;
    };
    mixByte(candidate_id);
    for (float value : input) {
        std::uint32_t bits = 0;
        static_assert(sizeof(bits) == sizeof(value));
        std::memcpy(&bits, &value, sizeof(bits));
        for (std::size_t byte = 0; byte < sizeof(bits); ++byte) {
            mixByte(static_cast<std::uint8_t>(
                (bits >> (byte * 8U)) & 0xffU));
        }
    }
    return revision == 0 ? 1 : revision;
}

std::array<float, kPredictStateDimension> encodeState(
    const PredictState & state) noexcept
{
    return {
        state.p_n,
        state.p_e,
        state.h,
        state.V,
        state.psi,
        state.h_dot,
        state.phi};
}

PredictState decodeState(
    const std::array<float, kPredictStateDimension> & state) noexcept
{
    return {
        state[0], state[1], state[2], state[3],
        state[4], state[5], state[6]};
}

bool stateFromPoseVelocity(
    const PoseVel & pose_velocity,
    float roll,
    PredictState & state) noexcept
{
    if (!pose_velocity.pos.allFinite() || !pose_velocity.vel.allFinite()
        || !std::isfinite(roll)) {
        return false;
    }

    const float velocity_north = pose_velocity.vel.x();
    const float velocity_east = pose_velocity.vel.y();
    const float velocity_down = pose_velocity.vel.z();
    const float horizontal_speed = std::hypot(velocity_north, velocity_east);
    const float speed = std::hypot(horizontal_speed, velocity_down);
    if (!(horizontal_speed > 1.0e-6F) || !std::isfinite(speed)) {
        return false;
    }

    state = {
        pose_velocity.pos.x(),
        pose_velocity.pos.y(),
        -pose_velocity.pos.z(),
        speed,
        std::atan2(velocity_east, velocity_north),
        -velocity_down,
        roll};
    return finiteState(state);
}

}  // namespace

const PredictInput * ManeuverCandidateTable::find(
    std::uint8_t candidate_id) const noexcept
{
    const auto index = static_cast<std::size_t>(candidate_id);
    return index < inputs.size() ? &inputs[index] : nullptr;
}

ManeuverCandidateTable makeLevelTurnCandidateTable(
    float raw_ground_speed_command,
    float height_command,
    float gravity) noexcept
{
    ManeuverCandidateTable table;
    constexpr float degrees_to_radians = static_cast<float>(M_PI) / 180.0F;
    for (std::size_t index = 0; index < table.inputs.size(); ++index) {
        const float roll = kCandidateRollDegrees[index] * degrees_to_radians;
        table.inputs[index] = {
            raw_ground_speed_command,
            height_command,
            0.0F,
            gravity * std::tan(roll)};
    }
    return table;
}

TrajectoryIntentSender::TrajectoryIntentSender(
    const TrajectoryPredict & predictor,
    const ManeuverCandidateTable & candidates)
: m_predictor(predictor), m_candidates(candidates)
{
}

bool TrajectoryIntentSender::buildForSelectedCandidate(
    std::uint64_t source_timestamp_us,
    std::uint8_t candidate_id,
    const PredictState & initial_state,
    const PredictStateCovariance & initial_covariance,
    TrajectoryIntentPacket & packet,
    std::uint64_t selection_epoch) const
{
    const PredictInput * input = m_candidates.find(candidate_id);
    if (input == nullptr) {
        return false;
    }

    return buildForCandidateInput(
        source_timestamp_us,
        candidate_id,
        *input,
        initial_state,
        initial_covariance,
        packet,
        selection_epoch);
}

bool TrajectoryIntentSender::buildForCandidateInput(
    std::uint64_t source_timestamp_us,
    std::uint8_t candidate_id,
    const PredictInput & candidate_input,
    const PredictState & initial_state,
    const PredictStateCovariance & initial_covariance,
    TrajectoryIntentPacket & packet,
    std::uint64_t selection_epoch) const
{
    if (candidate_id >= kManeuverCandidateCount
        || !usableInput(candidate_input)
        || !finiteState(initial_state)
        || !TrajectoryUncertainty::covarianceIsFiniteAndPsd(initial_covariance)) {
        return false;
    }

    const auto encoded_input = encodeInput(candidate_input);
    const PredictInput transmitted_input = decodeInput(encoded_input);
    if (!usableInput(transmitted_input)) {
        return false;
    }

    PredictState rollout_initial_state = initial_state;
    // Use exactly the transmitted command-filter seed on both sides.
    const float initial_roll_setpoint = std::isfinite(initial_state.phi_setpoint)
        ? initial_state.phi_setpoint : initial_state.phi;
    rollout_initial_state.phi_setpoint = initial_roll_setpoint;
    PredictionMeanTrajectory predicted_mean{};
    m_predictor.predict(
        rollout_initial_state,
        transmitted_input,
        kPredictionStepSeconds,
        predicted_mean);
    const TrajectorySample compressed_mean =
        m_predictor.extractKeySamples(predicted_mean);
    if (!validateKeySamples(compressed_mean)) {
        return false;
    }

    TrajectoryIntentPacket candidate_packet{};
    candidate_packet.source_timestamp_us = source_timestamp_us;
    candidate_packet.selection_epoch = selection_epoch;
    candidate_packet.candidate_id = candidate_id;
    candidate_packet.candidate_input = encoded_input;
    candidate_packet.candidate_input_revision = inputRevision(
        candidate_id, encoded_input);
    candidate_packet.initial_state = encodeState(initial_state);
    candidate_packet.initial_roll_setpoint_rad = initial_roll_setpoint;
    candidate_packet.initial_covariance = initial_covariance;
    candidate_packet.compressed_mean = compressed_mean;
    packet = candidate_packet;
    return true;
}

TrajectoryIntentReceiver::TrajectoryIntentReceiver(
    const TrajectoryPredict & predictor,
    const UncertaintyParams & uncertainty_params)
: m_predictor(predictor),
  m_uncertainty(uncertainty_params)
{
}

bool TrajectoryIntentReceiver::receive(
    const TrajectoryIntentPacket & packet,
    ReceivedTrajectoryIntent & received)
{
    const PredictInput input = decodeInput(packet.candidate_input);
    PredictState initial_state = decodeState(packet.initial_state);
    initial_state.phi_setpoint = packet.initial_roll_setpoint_rad;
    const auto & initial_covariance = packet.initial_covariance;
    if (packet.candidate_id >= kManeuverCandidateCount
        || packet.candidate_set_size == 0
        || packet.candidate_set_size > kManeuverCandidateCount
        || (packet.candidate_set_kind != CandidateSetKind::LegacyRoll
            && packet.candidate_set_kind
                != CandidateSetKind::V4SafeControl)
        || !usableInput(input)
        || packet.candidate_input_revision != inputRevision(
            packet.candidate_id, packet.candidate_input)
        || !finiteState(initial_state)
        || !std::isfinite(initial_state.phi_setpoint)
        || !validateKeySamples(packet.compressed_mean)
        || !TrajectoryUncertainty::covarianceIsFiniteAndPsd(initial_covariance)) {
        return false;
    }

    m_reconstructor.calculate_clamp_cubic_spline(packet.compressed_mean);
    PredictionMeanTrajectory reconstructed_mean{};
    PredictState roll_state = initial_state;
    for (std::size_t point = 0; point < kTrajectoryPointCount; ++point) {
        const float time_s = static_cast<float>(point) * kPredictionStepSeconds;
        const PoseVel pose_velocity = m_reconstructor.reconstruct(time_s);
        if (!stateFromPoseVelocity(
                pose_velocity, roll_state.phi, reconstructed_mean[point])) {
            return false;
        }
        reconstructed_mean[point].phi_setpoint = roll_state.phi_setpoint;
        if (point + 1 < kTrajectoryPointCount) {
            roll_state = m_predictor.stepRK4(
                roll_state, input, kPredictionStepSeconds);
        }
    }

    ReceivedTrajectoryIntent candidate_received{};
    candidate_received.planning_observation_us = packet.planning_observation_us;
    candidate_received.source_timestamp_us = packet.source_timestamp_us;
    candidate_received.selection_epoch = packet.selection_epoch;
    candidate_received.candidate_id = packet.candidate_id;
    candidate_received.candidate_set_size = packet.candidate_set_size;
    candidate_received.candidate_set_kind = packet.candidate_set_kind;
    candidate_received.candidate_input = input;
    candidate_received.candidate_input_revision =
        packet.candidate_input_revision;
    candidate_received.source_execution_input = decodeInput(packet.source_execution_input);
    // Auxiliary execution metadata must not cancel seven valid candidates.
    candidate_received.source_execution_input_available =
        packet.source_execution_input_available
        && usableInput(candidate_received.source_execution_input)
        && candidate_received.source_execution_input.V_cmd > 0.0F;
    candidate_received.reconstructed_mean = reconstructed_mean;
    PredictionInputTrajectory inputs{};
    inputs.fill(input);
    if (!m_uncertainty.propagateAlongMean(
            m_predictor,
            reconstructed_mean,
            initial_covariance,
            inputs,
            kPredictionStepSeconds,
            candidate_received.cone)) {
        return false;
    }

    received = candidate_received;
    return true;
}

bool TrajectoryIntentReceiver::executionStateAt(
    const ReceivedTrajectoryIntent & intent,
    std::uint64_t timestamp_us,
    PredictState & state,
    PredictStateCovariance & covariance) const
{
    return executionStateAt(TrajectoryExecutionSample::from(intent), timestamp_us, state, covariance);
}

bool TrajectoryIntentReceiver::executionStateAt(
    const TrajectoryExecutionSample & sample, std::uint64_t timestamp_us,
    PredictState & state, PredictStateCovariance & covariance) const
{
    if (timestamp_us < sample.source_timestamp_us) return false;
    auto aligned_state = sample.state;
    auto aligned_covariance = sample.covariance;
    if (timestamp_us != sample.source_timestamp_us) {
        if (!sample.input_available
            || !m_uncertainty.compensateFusionHorizonDelay(
                m_predictor, sample.input,
                static_cast<float>(timestamp_us - sample.source_timestamp_us) * 1e-6F,
                aligned_state, aligned_covariance)) {
            return false;
        }
    }
    state = aligned_state;
    covariance = aligned_covariance;
    return true;
}

}  // namespace collision_avoidance::estimation
