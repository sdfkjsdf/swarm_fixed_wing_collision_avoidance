#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include <collision_avoidance/estimation/reconstruction/ReconstructTrajectory.hpp>
#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryUncertainty.hpp>

namespace collision_avoidance::estimation
{

// The shared evaluation clock also serves double-precision scheduling callers.
inline constexpr double kTrajectoryIntentStepSeconds = 0.1;
inline constexpr double kTrajectoryIntentHorizonSeconds =
    static_cast<double>(kTrajectoryPointCount - 1)
    * kTrajectoryIntentStepSeconds;
inline constexpr std::size_t kManeuverCandidateCount = 7;
inline constexpr std::size_t kTrajectoryIntentInputDimension = 4;

enum class ManeuverCandidateId : std::uint8_t
{
    RollMinus50 = 0,
    RollMinus30,
    RollMinus15,
    RollZero,
    RollPlus15,
    RollPlus30,
    RollPlus50,
};

enum class CandidateSetKind : std::uint8_t
{
    LegacyRoll = 0,
    V4SafeControl = 1,
};

enum class SelectedManeuverState : std::uint8_t
{
    Unconfirmed, Standby, Avoiding, Recovering
};

struct ManeuverCandidateTable
{
    std::array<PredictInput, kManeuverCandidateCount> inputs{};

    const PredictInput * find(std::uint8_t candidate_id) const noexcept;
};

ManeuverCandidateTable makeLevelTurnCandidateTable(
    float raw_ground_speed_command,
    float height_command,
    float gravity = 9.80665F) noexcept;

/* Fixed-size, ROS-independent A-to-B payload. Predictor parameters, horizon
   and sample times remain a preflight contract.  The selected candidate's
   actual input is dynamic and therefore travels with the compact mean. */
struct TrajectoryIntentPacket
{
    // On prospective candidates source_timestamp_us is the curve origin.
    std::uint64_t planning_observation_us{0};
    std::uint64_t source_timestamp_us{0};
    std::uint64_t selection_epoch{0};
    std::array<float, kPredictStateDimension> initial_state{};
    float initial_roll_setpoint_rad{0.0F};
    std::array<float,
        kPredictStateDimension * kPredictStateDimension> initial_covariance{};
    TrajectorySample compressed_mean{};
    std::uint8_t candidate_id{
        static_cast<std::uint8_t>(ManeuverCandidateId::RollZero)};
    SelectedManeuverState selected_state{SelectedManeuverState::Unconfirmed};
    // Shared metadata for one (selection epoch, source timestamp) set.
    std::uint8_t candidate_set_size{1};
    CandidateSetKind candidate_set_kind{CandidateSetKind::LegacyRoll};
    // [V_cmd, h_cmd, h_dot_cmd, a_lat_cmd].  h_cmd may be NaN when unused.
    std::array<float, kTrajectoryIntentInputDimension> candidate_input{};
    // Deterministic identity of candidate_id + transmitted float32 input.
    std::uint64_t candidate_input_revision{0};
    // Last locally published control held at source_timestamp_us, NOT the
    // hypothetical candidate. This is not an acknowledgement from PX4.
    std::array<float, kTrajectoryIntentInputDimension> source_execution_input{};
    bool source_execution_input_available{false};
};

static_assert(std::is_trivially_copyable_v<TrajectoryIntentPacket>);

struct ReceivedTrajectoryIntent
{
    // On prospective candidates source_timestamp_us is the curve origin.
    std::uint64_t planning_observation_us{0};
    std::uint64_t source_timestamp_us{0};
    std::uint64_t selection_epoch{0};
    std::uint8_t candidate_id{0};
    std::uint8_t candidate_set_size{0};
    CandidateSetKind candidate_set_kind{CandidateSetKind::LegacyRoll};
    PredictInput candidate_input{};
    std::uint64_t candidate_input_revision{0};
    PredictInput source_execution_input{};
    bool source_execution_input_available{false};
    PredictionMeanTrajectory reconstructed_mean{};
    TrajectoryCone cone{};
};

inline bool sameInput(const PredictInput &a, const PredictInput &b)
{
    return a.V_cmd == b.V_cmd && a.h_dot_cmd == b.h_dot_cmd && a.a_lat_cmd == b.a_lat_cmd
        && (a.h_cmd == b.h_cmd || (std::isnan(a.h_cmd) && std::isnan(b.h_cmd)));
}

// State and executed input shared by all candidates in one source publication.
struct TrajectoryExecutionSample
{
    std::uint64_t source_timestamp_us{};
    PredictState state{};
    PredictStateCovariance covariance{};
    PredictInput input{};
    bool input_available{};

    static TrajectoryExecutionSample from(const ReceivedTrajectoryIntent & intent) noexcept
    {
        return {intent.source_timestamp_us, intent.cone.front().mean,
            intent.cone.front().state_covariance, intent.source_execution_input,
            intent.source_execution_input_available};
    }
};

/* A-side module: legacy callers may resolve an ID through the fixed table;
   dynamic callers supply the actual candidate input.  Both paths predict and
   build the same compact payload. */
class TrajectoryIntentSender
{
public:
    TrajectoryIntentSender(
        const TrajectoryPredict & predictor,
        const ManeuverCandidateTable & candidates);

    bool buildForSelectedCandidate(
        std::uint64_t source_timestamp_us,
        std::uint8_t candidate_id,
        const PredictState & initial_state,
        const PredictStateCovariance & initial_covariance,
        TrajectoryIntentPacket & packet,
        std::uint64_t selection_epoch = 0) const;

    bool buildForCandidateInput(
        std::uint64_t source_timestamp_us,
        std::uint8_t candidate_id,
        const PredictInput & candidate_input,
        const PredictState & initial_state,
        const PredictStateCovariance & initial_covariance,
        TrajectoryIntentPacket & packet,
        std::uint64_t selection_epoch = 0) const;

private:
    TrajectoryPredict m_predictor;
    ManeuverCandidateTable m_candidates;
};

/* B-side module: consumes the copied/deserialized packet, reconstructs the
   46-point mean and propagates P0 along that reconstructed mean. */
class TrajectoryIntentReceiver
{
public:
    TrajectoryIntentReceiver(
        const TrajectoryPredict & predictor,
        const UncertaintyParams & uncertainty_params = {});

    bool receive(
        const TrajectoryIntentPacket & packet,
        ReceivedTrajectoryIntent & received);

    // Extrapolate the source state/covariance under the reported held control
    // before starting a new hypothetical maneuver. Unreported input switches
    // during transport remain prediction uncertainty, not observed history.
    bool executionStateAt(
        const TrajectoryExecutionSample & sample, std::uint64_t timestamp_us,
        PredictState & state, PredictStateCovariance & covariance) const;
    bool executionStateAt(
        const ReceivedTrajectoryIntent & intent,
        std::uint64_t timestamp_us,
        PredictState & state,
        PredictStateCovariance & covariance) const;

private:
    TrajectoryPredict m_predictor;
    TrajectoryUncertainty m_uncertainty;
    ReconstructTrajectory m_reconstructor;
};

}  // namespace collision_avoidance::estimation
