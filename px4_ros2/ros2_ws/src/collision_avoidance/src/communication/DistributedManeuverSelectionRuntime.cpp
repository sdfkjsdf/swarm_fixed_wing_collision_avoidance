#include <collision_avoidance/communication/DistributedManeuverSelectionRuntime.hpp>
#include <collision_avoidance/communication/StoppedObservationExport.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace collision_avoidance::communication
{
namespace
{

selection::ManeuverSelectionWorkerParams withAircraftIdentity(
    int vehicle_id,
    int total_agent_count,
    const selection::ManeuverSelectionWorkerParams & params)
{
    auto result = params;
    result.vehicle_id = vehicle_id;
    result.total_agent_count = total_agent_count;
    return result;
}

}  // namespace

DistributedManeuverSelectionRuntime::DistributedManeuverSelectionRuntime(
    rclcpp::Node & node,
    int vehicle_id,
    int total_agent_count,
    const selection::ManeuverSelectionWorkerParams & worker_params,
    DecisionCallback decision_callback, PeerIntentCallback peer_intent_callback)
: m_node(node),
  m_vehicle_id(vehicle_id),
  m_total_agent_count(total_agent_count),
  m_decision_callback(std::move(decision_callback)),
  m_worker(withAircraftIdentity(vehicle_id, total_agent_count, worker_params))
{
    // Candidate generation and exchange may warm up before Formation, but the
    // AMAC execution state is armed only by the Formation lifecycle.
    m_worker.setActivationEnabled(false);


    if (total_agent_count < 2
        || total_agent_count
            > static_cast<int>(selection::kMaximumSelectionAircraft)
        || vehicle_id < 0 || vehicle_id >= total_agent_count) {
        RCLCPP_WARN(
            m_node.get_logger(),
            "[maneuver-selection] runtime disabled: expected 2..%zu agents "
            "and a valid vehicle ID (vehicle=%d agents=%d)",
            selection::kMaximumSelectionAircraft,
            vehicle_id,
            total_agent_count);
        return;
    }

    const std::string own_intent_topic =
        "/common/px4_" + std::to_string(m_vehicle_id) + "/trajectory_intent";
    const std::string belief_topic =
        "/common/px4_" + std::to_string(m_vehicle_id)
        + "/trans_estimator_trajectory_belief";
    const std::string airspeed_topic =
        "/px4_" + std::to_string(m_vehicle_id)
        + "/fmu/out/airspeed_validated_v1";
    const std::size_t intent_history_depth =
        requiredTrajectoryIntentHistoryDepth(
            worker_params.coordination_delay_us,
            worker_params.trajectory_refresh_period_us);

    m_intent_publisher = std::make_unique<TrajectoryIntentPublisher>(
        m_node, own_intent_topic, intent_history_depth, worker_params.stopped_stage_timing_enabled);
    m_decision_publisher = m_node.create_publisher<
        collision_avoidance::msg::ManeuverCoordination>(
        "/common/px4_" + std::to_string(m_vehicle_id)
            + "/maneuver_selection_decision",
        rclcpp::SensorDataQoS());

    if (worker_params.dependency_return_enabled) {
        m_dependency_publisher = m_node.create_publisher<DependencyMessage>(
            "/common/px4_" + std::to_string(m_vehicle_id) + "/return_dependency",
            rclcpp::SensorDataQoS());
    }
    if (worker_params.joint_return_enabled) {
        m_return_publisher = m_node.create_publisher<ReturnMessage>(
            "/common/px4_" + std::to_string(m_vehicle_id) + "/return_coordination",
            rclcpp::SensorDataQoS());
    }

    m_intent_subscriptions.reserve(
        static_cast<std::size_t>(total_agent_count - 1));
    m_decision_subscriptions.reserve(
        static_cast<std::size_t>(total_agent_count - 1));
    for (int remote_vehicle_id = 0;
         remote_vehicle_id < total_agent_count; ++remote_vehicle_id) {
        if (remote_vehicle_id == m_vehicle_id) {
            continue;
        }
        if (m_dependency_publisher) {
            m_dependency_subscriptions.push_back(m_node.create_subscription<DependencyMessage>(
                "/common/px4_" + std::to_string(remote_vehicle_id) + "/return_dependency",
                rclcpp::SensorDataQoS(),
                [this, remote_vehicle_id](DependencyMessage::ConstSharedPtr message) {
                    if (message->vehicle_id != remote_vehicle_id ||
                        message->aircraft_count != m_total_agent_count) return;
                    selection::DependencyReport vote;
                    vote.sequence = message->sequence;
                    vote.stamp_us = message->stamp_us;
                    vote.activation_us = message->activation_us;
                    vote.request_us = message->request_us;
                    vote.revision = message->revision;
                    vote.nominal_published_us = message->nominal_published_us;
                    vote.seen_activation_us = message->seen_activation_us;
                    vote.seen_revision = message->seen_revision;
                    vote.allow_peer_first = message->allow_peer_first;
                    vote.must_wait = message->must_wait;
                    vote.blocked = message->blocked;
                    vote.unconfirmed = message->unconfirmed;
                    vote.faults = message->faults;
                    vote.active = message->active;
                    vote.ready = message->ready;
                    vote.released = message->released;
                    if (!m_worker.pushDependencyReport(remote_vehicle_id, vote)) {
                        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 1000,
                            "Dependency return input dropped");
                    }
                }));
        }
        if (m_return_publisher) {
            m_return_subscriptions.push_back(m_node.create_subscription<ReturnMessage>(
                "/common/px4_" + std::to_string(remote_vehicle_id) + "/return_coordination",
                rclcpp::SensorDataQoS(),
                [this, remote_vehicle_id](ReturnMessage::ConstSharedPtr message) {
                    if (message->vehicle_id != remote_vehicle_id ||
                        message->aircraft_count != m_total_agent_count) return;
                    selection::ReturnReport vote;
                    vote.sequence = message->sequence;
                    vote.stamp_us = message->stamp_us;
                    vote.activation_us = message->activation_us;
                    vote.request_us = message->request_us;
                    vote.ready_us = message->ready_us;
                    vote.target_us = message->target_us;
                    vote.participants = message->participants;
                    vote.active = message->active;
                    vote.safe = message->safe;
                    vote.completed = message->completed;
                    if (!m_worker.pushReturnReport(remote_vehicle_id, vote)) {
                        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 1000,
                            "Joint return input dropped");
                    }
                }));
        }
        const std::string remote_intent_topic =
            "/common/px4_" + std::to_string(remote_vehicle_id)
            + "/trajectory_intent";
        m_intent_subscriptions.push_back(
            std::make_unique<TrajectoryIntentSubscription>(
                m_node,
                remote_intent_topic,
                [this, remote_vehicle_id, peer_intent_callback](
                    const estimation::TrajectoryIntentPacket & packet) {
                    if (peer_intent_callback) peer_intent_callback(remote_vehicle_id, packet);
                    if (!m_worker.pushRemoteIntent(
                            remote_vehicle_id, packet)) {
                        RCLCPP_WARN_THROTTLE(
                            m_node.get_logger(), *m_node.get_clock(), 1000,
                            "[maneuver-selection] remote intent input queue full");
                    }
                },
                intent_history_depth, worker_params.stopped_stage_timing_enabled));
        const std::string remote_decision_topic =
            "/common/px4_" + std::to_string(remote_vehicle_id)
            + "/maneuver_selection_decision";
        m_decision_subscriptions.push_back(
            m_node.create_subscription<
                collision_avoidance::msg::ManeuverCoordination>(
                remote_decision_topic,
                rclcpp::SensorDataQoS(),
                [this, remote_vehicle_id](
                    collision_avoidance::msg::ManeuverCoordination::
                        ConstSharedPtr message) {
                    selection::ManeuverSelectionPeerDecision decision;
                    if (m_measure_pipeline) {
                        decision.callback_steady_ns = selection::StoppedStageTiming::now();
                        decision.callback_wall_ns = selection::StoppedStageTiming::wallNow();
                    }
                    decision.vehicle_id = message->vehicle_id;
                    decision.recovery_active = message->recovery_active;
                    decision.recovery_timestamp_us = message->recovery_timestamp_us;
                    const auto & recovery = message->recovery_input;
                    decision.recovery_input = {recovery[0], recovery[1], recovery[2], recovery[3]};
                    decision.selection_timestamp_us =
                        message->selection_timestamp_us;
                    decision.local_selection_epoch =
                        message->local_selection_epoch;
                    std::copy(
                        message->selected_candidate_ids.begin(),
                        message->selected_candidate_ids.end(),
                        decision.selected_candidate_ids.begin());
                    decision.selected_candidate_valid_mask =
                        message->selected_candidate_valid_mask;
                    std::copy(
                        message->selected_candidate_input_revisions.begin(),
                        message->selected_candidate_input_revisions.end(),
                        decision.selected_candidate_input_revisions.begin());
                    std::copy(
                        message->selected_candidate_source_timestamps_us.begin(),
                        message->selected_candidate_source_timestamps_us.end(),
                        decision.selected_candidate_source_timestamps_us.begin());
                    decision.selected_v4_cutover =
                        message->selected_v4_cutover;
                    decision.ownship_candidate_id =
                        message->ownship_candidate_id;
                    decision.ownship_candidate_valid =
                        message->ownship_candidate_valid;
                    decision.proposal_timestamp_us =
                        message->proposal_timestamp_us;
                    decision.proposal_epoch = message->proposal_epoch;
                    std::copy(
                        message->proposed_candidate_ids.begin(),
                        message->proposed_candidate_ids.end(),
                        decision.proposed_candidate_ids.begin());
                    decision.proposed_candidate_valid_mask =
                        message->proposed_candidate_valid_mask;
                    std::copy(
                        message->proposed_candidate_input_revisions.begin(),
                        message->proposed_candidate_input_revisions.end(),
                        decision.proposed_candidate_input_revisions.begin());
                    std::copy(
                        message->proposed_candidate_source_timestamps_us.begin(),
                        message->proposed_candidate_source_timestamps_us.end(),
                        decision.proposed_candidate_source_timestamps_us.begin());
                    decision.proposed_v4_cutover =
                        message->proposed_v4_cutover;
                    decision.proposed_component_graph =
                        message->proposed_component_graph;
                    decision.proposed_candidate_library_hash =
                        message->proposed_candidate_library_hash;
                    decision.proposed_graph_hash =
                        message->proposed_graph_hash;
                    decision.proposed_component_hash =
                        message->proposed_component_hash;
                    decision.proposed_component_solution_hash =
                        message->proposed_component_solution_hash;
                    decision.proposal_valid = message->proposal_valid;
                    decision.proposal_consensus_confirmed =
                        message->proposal_consensus_confirmed;
                    decision.coordination_qualified =
                        message->coordination_qualified;
                    decision.activation_requested =
                        message->activation_requested;
                    decision.activation_just_started =
                        message->activation_just_started;
                    decision.activation_timestamp_us =
                        message->activation_timestamp_us;
                    decision.local_activation_request_timestamp_us =
                        message->local_activation_request_timestamp_us;
                    decision.command_execution_requested =
                        message->command_execution_requested;
                    decision.nominal_setpoint_available =
                        message->nominal_setpoint_available;
                    decision.nominal_setpoint_timestamp_us =
                        message->nominal_setpoint_timestamp_us;
                    decision.nominal_ground_speed_command_mps =
                        message->nominal_ground_speed_command_mps;
                    decision.nominal_altitude_command_m =
                        message->nominal_altitude_command_m;
                    decision.nominal_lateral_acceleration_mps2 =
                        message->nominal_lateral_acceleration_mps2;
                    decision.post_release_evaluated =
                        message->post_release_evaluated;
                    decision.post_release_safe = message->post_release_safe;
                    decision.post_release_evaluation_timestamp_us =
                        message->post_release_evaluation_timestamp_us;
                    decision.v4_horizon_local_gate_active =
                        message->v4_horizon_local_gate_active;
                    decision.v4_control_architecture =
                        static_cast<selection::V4ControlArchitecture>(
                            message->v4_control_architecture);
                    decision.v4_cutover_candidate_ready =
                        message->v4_enabled
                        && !message->v4_shadow_only
                        && message->v4_shadow_evaluated
                        && message->v4_shadow_status
                            == static_cast<std::uint8_t>(
                                selection::V4ShadowEvaluationStatus::
                                    CoreEvaluated)
                        && message->v4_candidate_status
                            == static_cast<std::uint8_t>(
                                selection::
                                    SafeControlCandidateAdapterStatus::Valid)
                        && message->v4_candidate_count > 0
                        && message->v4_candidate_count
                            <= selection::kMaximumSafeControlCandidates;
                    if (!m_worker.pushRemoteDecision(
                            remote_vehicle_id, decision)) {
                        RCLCPP_WARN_THROTTLE(
                            m_node.get_logger(), *m_node.get_clock(), 1000,
                            "[maneuver-selection] remote decision input queue full");
                    }
                }));
    }
    m_measure_pipeline = worker_params.stopped_stage_timing_enabled;
    if (m_measure_pipeline) m_decision_sends.reserve(selection::StoppedStageTiming::capacity);
    m_belief_subscription =
        m_node.create_subscription<px4_msgs::msg::EstimatorTrajectoryBelief>(
            belief_topic,
            rclcpp::SensorDataQoS(),
            [this](
                px4_msgs::msg::EstimatorTrajectoryBelief::ConstSharedPtr message,
                const rclcpp::MessageInfo & info) {
                onBelief(*message, info);
            });
    if (worker_params.v4_safe_control_enabled) {
        m_airspeed_subscription =
            m_node.create_subscription<px4_msgs::msg::AirspeedValidated>(
                airspeed_topic,
                rclcpp::SensorDataQoS(),
                [this](
                    px4_msgs::msg::AirspeedValidated::ConstSharedPtr message) {
                    onAirspeed(*message);
                });
    }
    m_output_timer = m_node.create_wall_timer(
        std::chrono::milliseconds(10),
        [this]() { drainWorkerOutput(); });

    if (!m_worker.start()) {
        RCLCPP_ERROR(
            m_node.get_logger(),
            "[maneuver-selection] failed to start worker for vehicle %d",
            m_vehicle_id);
        m_output_timer.reset();
        m_airspeed_subscription.reset();
        m_belief_subscription.reset();
        m_intent_subscriptions.clear();
        m_decision_subscriptions.clear();
        m_intent_publisher.reset();
        m_decision_publisher.reset();
        return;
    }

    m_enabled = true;
    RCLCPP_INFO(
        m_node.get_logger(),
        "[maneuver-selection] vehicle=%d peers=%d belief='%s' tas='%s' "
        "tx='%s'",
        m_vehicle_id,
        m_total_agent_count - 1,
        belief_topic.c_str(),
        airspeed_topic.c_str(),
        own_intent_topic.c_str());
}

DistributedManeuverSelectionRuntime::~DistributedManeuverSelectionRuntime()
{
    m_output_timer.reset();
    m_airspeed_subscription.reset();
    m_belief_subscription.reset();
    m_intent_subscriptions.clear();
    m_decision_subscriptions.clear();
    m_worker.stop();
    m_decision_publisher.reset();
    m_intent_publisher.reset();
}

bool DistributedManeuverSelectionRuntime::enabled() const noexcept
{
    return m_enabled;
}

void DistributedManeuverSelectionRuntime::stopAndWriteStageTiming(std::ostream & out)
{
    m_worker.stopAndWriteStageTiming(out);
    if (m_measure_pipeline) {
        for (const auto & r : m_decision_sends) {
            out << "[stop-decision-send]," << m_vehicle_id << ',' << r.stamp_us << ','
                << r.steady_ns << ',' << r.wall_ns << '\n';
        }
        out << "[stop-decision-send-end]," << m_vehicle_id << ',' << m_decision_sends.size()
            << ',' << m_decision_send_drops << '\n';
    }
    if (m_intent_publisher) m_intent_publisher->writeStoppedTiming(out, m_vehicle_id);
    std::size_t subscription_index = 0;
    for (int peer = 0; peer < m_total_agent_count; ++peer) {
        if (peer != m_vehicle_id && subscription_index < m_intent_subscriptions.size()) {
            m_intent_subscriptions[subscription_index++]->writeStoppedTiming(out, m_vehicle_id, peer);
        }
    }
    writeStoppedBudget(out, m_vehicle_id, "worker", m_worker.stoppedBudgetTraces());
    if (const auto * records = m_worker.stoppedGraphDiagnostics()) {
        out << "[stop-observation-begin],1," << m_vehicle_id
            << ",graph,/common/px4_" << m_vehicle_id
            << "/interaction_graph_diagnostics,collision_avoidance/msg/InteractionGraphDiagnostics,"
            << records->size << ',' << records->dropped << '\n';
        for (std::size_t i=0; i<records->size; ++i) {
            const auto & record = records->records[i];
            writeStoppedMessage(out, record.wall_ns, graphDiagnosticsMessage(
                record.value, m_worker.interactionGraphParamsForDiagnostics()));
        }
        out << "[stop-observation-end]," << m_vehicle_id << ",graph," << records->size << '\n';
    }
}

void DistributedManeuverSelectionRuntime::setActivationEnabled(
    bool enabled) noexcept
{
    m_worker.setActivationEnabled(enabled);
}

bool DistributedManeuverSelectionRuntime::pushNominalSetpoint(
    const selection::ManeuverSelectionNominalSetpointSnapshot & snapshot)
    noexcept
{
    const bool accepted = m_worker.pushNominalSetpoint(snapshot);
    if (!accepted) {
        RCLCPP_WARN_THROTTLE(
            m_node.get_logger(), *m_node.get_clock(), 1000,
            "[maneuver-selection] nominal setpoint input queue full");
    }
    return accepted;
}

bool DistributedManeuverSelectionRuntime::pushPublishedSetpoint(
    const selection::ManeuverSelectionPublishedSetpointSnapshot & snapshot) noexcept
{
    const bool accepted = m_worker.pushPublishedSetpoint(snapshot);
    if (!accepted) {
        RCLCPP_WARN_THROTTLE(
            m_node.get_logger(), *m_node.get_clock(), 1000,
            "[maneuver-selection] published setpoint history input queue full");
    }
    return accepted;
}

void DistributedManeuverSelectionRuntime::onBelief(
    const px4_msgs::msg::EstimatorTrajectoryBelief & message,
    const rclcpp::MessageInfo & info)
{
    selection::BeliefArrivalTiming arrival;
    if (m_measure_pipeline) {
        arrival.callback_ns = selection::StoppedStageTiming::now();
        arrival.callback_wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const auto received = info.get_rmw_message_info().received_timestamp;
        if (received > 0) arrival.middleware_received_ns = received;
    }
    selection::ManeuverSelectionBeliefSnapshot snapshot;
    snapshot.timestamp_us = message.timestamp;
    snapshot.timestamp_sample_us = message.timestamp_sample;
    snapshot.valid = message.valid;
    std::copy(
        message.attitude_q.begin(), message.attitude_q.end(),
        snapshot.belief.attitude_q.begin());
    std::copy(
        message.velocity.begin(), message.velocity.end(),
        snapshot.belief.velocity_ned.begin());
    std::copy(
        message.position.begin(), message.position.end(),
        snapshot.belief.position_ned.begin());

    std::size_t packed_index = 0;
    for (std::size_t row = 0;
         row < estimation::kEstimatorBeliefDimension; ++row) {
        for (std::size_t column = row;
             column < estimation::kEstimatorBeliefDimension; ++column) {
            const float value = message.covariance_upper_triangle[packed_index++];
            snapshot.belief.covariance[
                row * estimation::kEstimatorBeliefDimension + column] = value;
            snapshot.belief.covariance[
                column * estimation::kEstimatorBeliefDimension + row] = value;
        }
    }

    if (!m_worker.pushOwnshipBelief(snapshot, arrival)) {
        RCLCPP_WARN_THROTTLE(
            m_node.get_logger(), *m_node.get_clock(), 1000,
            "[maneuver-selection] belief input queue full");
    }
}

void DistributedManeuverSelectionRuntime::onAirspeed(
    const px4_msgs::msg::AirspeedValidated & message)
{
    selection::ManeuverSelectionAirspeedSnapshot snapshot;
    snapshot.timestamp_us = message.timestamp;
    snapshot.true_airspeed_mps = message.true_airspeed_m_s;
    snapshot.px4_airspeed_source = message.airspeed_source;
    snapshot.valid = message.airspeed_source
            != px4_msgs::msg::AirspeedValidated::SOURCE_DISABLED
        && std::isfinite(message.true_airspeed_m_s)
        && message.true_airspeed_m_s > 0.0F;
    if (!m_worker.pushAirspeed(snapshot)) {
        RCLCPP_WARN_THROTTLE(
            m_node.get_logger(), *m_node.get_clock(), 1000,
            "[maneuver-selection] airspeed input queue full");
    }
}

void DistributedManeuverSelectionRuntime::drainWorkerOutput()
{
    std::optional<selection::ManeuverSelectionDecision> latest_control_decision;
    const auto output_count = m_worker.pendingOutputCount();
    for (std::size_t output_index = 0; output_index < output_count; ++output_index) {
        const auto output = m_worker.tryPopOutput();
        if (!output) break;
        if (m_intent_publisher && output->intent_packet_count > 0
            && !m_intent_publisher->publishRefresh(output->intent_packets,
                output->intent_packet_count, output->selected_refresh)) {
            RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 1000,
                "[maneuver-selection] inconsistent trajectory batch; not published");
        }
        if (output->has_decision) {
            if (m_decision_publisher) {
                collision_avoidance::msg::ManeuverCoordination message;
                const auto & decision = output->decision;
                message.selection_timestamp_us =
                    decision.selection_timestamp_us;
                message.vehicle_id = decision.vehicle_id;
                message.recovery_active = decision.recovery_active;
                message.recovery_timestamp_us = decision.recovery_timestamp_us;
                const auto & command = decision.ownship_input;
                message.recovery_input = {command.V_cmd, command.h_cmd,
                                          command.h_dot_cmd, command.a_lat_cmd};
                message.aircraft_count = static_cast<std::uint8_t>(
                    decision.aircraft_count);
                message.local_selection_epoch =
                    decision.local_selection_epoch;
                std::copy(
                    decision.selection_epochs_by_aircraft.begin(),
                    decision.selection_epochs_by_aircraft.end(),
                    message.selection_epochs_by_aircraft.begin());
                message.selected_combination_index =
                    static_cast<std::uint16_t>(
                        decision.selected_combination_index);
                message.evaluated_combination_count =
                    static_cast<std::uint16_t>(
                        decision.evaluated_combination_count);
                message.evaluated_valid_combination_count =
                    static_cast<std::uint16_t>(
                        decision.evaluated_valid_combination_count);
                message.evaluated_safe_combination_count =
                    static_cast<std::uint16_t>(
                        decision.evaluated_safe_combination_count);
                message.maximum_evaluated_minimum_ad_m = static_cast<float>(
                    decision.maximum_evaluated_minimum_ad_m);
                message.selected_combination_safe =
                    decision.selected_combination_safe;
                message.nominal_setpoint_available =
                    decision.nominal_setpoint_available;
                message.nominal_setpoint_timestamp_us =
                    decision.nominal_setpoint_timestamp_us;
                message.nominal_ground_speed_command_mps = static_cast<float>(
                    decision.nominal_ground_speed_command_mps);
                message.nominal_altitude_command_m = static_cast<float>(
                    decision.nominal_altitude_command_m);
                message.nominal_lateral_acceleration_mps2 =
                    static_cast<float>(
                        decision.nominal_lateral_acceleration_mps2);
                message.cpa_clear = decision.cpa_clear;
                message.post_release_evaluated =
                    decision.post_release_evaluated;
                message.post_release_safe = decision.post_release_safe;
                message.post_release_minimum_ad_m = static_cast<float>(
                    decision.post_release_minimum_ad_m);
                message.post_release_evaluation_timestamp_us =
                    decision.post_release_evaluation_timestamp_us;
                message.post_release_peer_confirmed =
                    decision.post_release_peer_confirmed;
                message.safe_rejoin_active = decision.safe_rejoin_active;
                message.safe_rejoin_objective_applied =
                    decision.safe_rejoin_objective_applied;
                message.selected_nominal_rejoin_cost = static_cast<float>(
                    decision.selected_nominal_rejoin_cost);
                std::copy(
                    decision.selected_candidate_ids.begin(),
                    decision.selected_candidate_ids.end(),
                    message.selected_candidate_ids.begin());
                message.selected_candidate_valid_mask =
                    decision.selected_candidate_valid_mask;
                std::copy(
                    decision.selected_candidate_input_revisions.begin(),
                    decision.selected_candidate_input_revisions.end(),
                    message.selected_candidate_input_revisions.begin());
                std::copy(
                    decision.selected_candidate_source_timestamps_us.begin(),
                    decision.selected_candidate_source_timestamps_us.end(),
                    message.selected_candidate_source_timestamps_us.begin());
                message.selected_v4_cutover =
                    decision.selected_v4_cutover;
                message.ownship_candidate_id = decision.ownship_candidate_id;
                message.ownship_candidate_valid =
                    decision.ownship_candidate_valid;
                message.proposal_timestamp_us =
                    decision.proposal_timestamp_us;
                message.proposal_epoch = decision.proposal_epoch;
                std::copy(
                    decision.proposed_candidate_ids.begin(),
                    decision.proposed_candidate_ids.end(),
                    message.proposed_candidate_ids.begin());
                message.proposed_candidate_valid_mask =
                    decision.proposed_candidate_valid_mask;
                std::copy(
                    decision.proposed_candidate_input_revisions.begin(),
                    decision.proposed_candidate_input_revisions.end(),
                    message.proposed_candidate_input_revisions.begin());
                std::copy(
                    decision.proposed_candidate_source_timestamps_us.begin(),
                    decision.proposed_candidate_source_timestamps_us.end(),
                    message.proposed_candidate_source_timestamps_us.begin());
                message.proposed_v4_cutover =
                    decision.proposed_v4_cutover;
                message.proposed_component_graph =
                    decision.proposed_component_graph;
                message.proposed_candidate_library_hash =
                    decision.proposed_candidate_library_hash;
                message.proposed_graph_hash =
                    decision.proposed_graph_hash;
                message.proposed_component_hash =
                    decision.proposed_component_hash;
                message.proposed_component_solution_hash =
                    decision.proposed_component_solution_hash;
                message.proposal_valid = decision.proposal_valid;
                message.proposal_consensus_confirmed =
                    decision.proposal_consensus_confirmed;
                message.switch_superiority_evaluated =
                    decision.switch_superiority_evaluated;
                message.switch_clearly_superior =
                    decision.switch_clearly_superior;
                message.switch_current_cost = static_cast<float>(
                    decision.switch_current_cost);
                message.switch_proposed_cost = static_cast<float>(
                    decision.switch_proposed_cost);
                message.switch_current_minimum_ad_m = static_cast<float>(
                    decision.switch_current_minimum_ad_m);
                message.switch_proposed_minimum_ad_m = static_cast<float>(
                    decision.switch_proposed_minimum_ad_m);
                message.pmr_m = static_cast<float>(decision.pmr_m);
                message.masd_m = static_cast<float>(decision.masd_m);
                message.communication_delay_margin_m = static_cast<float>(
                    decision.communication_delay_margin_m);
                message.ad_m = static_cast<float>(decision.ad_m);
                message.reciprocal_cost_sum = static_cast<float>(
                    decision.reciprocal_cost_sum);
                message.activation_timestamp_us =
                    decision.activation_timestamp_us;
                message.local_activation_request_timestamp_us =
                    decision.local_activation_request_timestamp_us;
                message.deactivation_reason = static_cast<std::uint8_t>(
                    decision.deactivation_reason);
                message.coordination_qualified =
                    decision.coordination_qualified;
                message.new_best_accepted = decision.new_best_accepted;
                message.previous_best_retained =
                    decision.previous_best_retained;
                message.activation_requested = decision.activation_requested;
                message.command_execution_requested =
                    decision.command_execution_requested;
                message.v4_horizon_local_gate_active =
                    decision.v4_horizon_local_gate_active;
                message.activation_just_started =
                    decision.activation_just_started;
                message.activation_just_ended =
                    decision.activation_just_ended;
                message.formation_evaluated = decision.formation_evaluated;
                message.formation_inhibit = decision.formation_inhibit;
                message.formation_allow_new_activation =
                    decision.formation_allow_new_activation;
                message.formation_inhibited_threat_mask =
                    decision.formation_inhibited_threat_mask;
                message.v4_enabled = decision.v4_enabled;
                message.v4_shadow_only = decision.v4_shadow_only;
                message.v4_control_architecture = static_cast<std::uint8_t>(
                    decision.v4_control_architecture);
                message.v4_shadow_evaluated =
                    decision.v4_shadow_evaluated;
                message.v4_shadow_status = static_cast<std::uint8_t>(
                    decision.v4_shadow_status);
                message.v4_candidate_status = static_cast<std::uint8_t>(
                    decision.v4_candidates.status);
                message.v4_candidate_count = static_cast<std::uint8_t>(
                    decision.v4_candidates.candidate_count);
                if (m_dependency_publisher && output->dependency_report.sequence) {
                    const auto &vote = output->dependency_report;
                    DependencyMessage report;
                    report.vehicle_id = m_vehicle_id;
                    report.aircraft_count = m_total_agent_count;
                    report.sequence = vote.sequence;
                    report.stamp_us = vote.stamp_us;
                    report.activation_us = vote.activation_us;
                    report.request_us = vote.request_us;
                    report.revision = vote.revision;
                    report.nominal_published_us = vote.nominal_published_us;
                    report.seen_activation_us = vote.seen_activation_us;
                    report.seen_revision = vote.seen_revision;
                    report.allow_peer_first = vote.allow_peer_first;
                    report.must_wait = vote.must_wait;
                    report.blocked = vote.blocked;
                    report.unconfirmed = vote.unconfirmed;
                    report.faults = vote.faults;
                    report.active = vote.active;
                    report.ready = vote.ready;
                    report.released = vote.released;
                    m_dependency_publisher->publish(report);
                }
                if (m_return_publisher && output->return_report.sequence) {
                    const auto &vote = output->return_report;
                    ReturnMessage report;
                    report.vehicle_id = m_vehicle_id;
                    report.aircraft_count = m_total_agent_count;
                    report.sequence = vote.sequence;
                    report.stamp_us = vote.stamp_us;
                    report.activation_us = vote.activation_us;
                    report.request_us = vote.request_us;
                    report.ready_us = vote.ready_us;
                    report.target_us = vote.target_us;
                    report.participants = vote.participants;
                    report.active = vote.active;
                    report.safe = vote.safe;
                    report.completed = vote.completed;
                    m_return_publisher->publish(report);
                }
                if (m_measure_pipeline) {
                    if (m_decision_sends.size() < selection::StoppedStageTiming::capacity) {
                        m_decision_sends.push_back({message.recovery_timestamp_us,
                            selection::StoppedStageTiming::now(), selection::StoppedStageTiming::wallNow()});
                    } else {
                        ++m_decision_send_drops;
                    }
                }
                m_decision_publisher->publish(message);
            }
            latest_control_decision = output->decision;
            const auto & recovery = output->recovery_trace;
            if (recovery.event) {
                RCLCPP_INFO(m_node.get_logger(),
                    "[recovery] vehicle=%d stamp_us=%llu event=%s reason=%s peer=%d "
                    "peer_report_us=%llu peer_state_us=%llu",
                    m_vehicle_id, static_cast<unsigned long long>(output->decision.recovery_timestamp_us),
                    recovery.event, recovery.reason, recovery.peer,
                    static_cast<unsigned long long>(recovery.peer_report_us),
                    static_cast<unsigned long long>(recovery.peer_state_us));
            }
            RCLCPP_DEBUG(
                m_node.get_logger(),
                "[maneuver-selection] vehicle=%d selected_epoch=%llu "
                "proposal_epoch=%llu remote_epoch=%llu qualified=%d "
                "proposal_confirmed=%d switch_eval=%d superior=%d "
                "accepted=%d own=%u threat=%u AD=%.3f active=%d "
                "execute=%d h_local=%d h_gate=%d h_worst=%.3f "
                "formation_eval=%d formation_inhibit=%d "
                "formation_allow=%d formation_mask=0x%08x "
                "start=%d end=%d reason=%u",
                m_vehicle_id,
                static_cast<unsigned long long>(
                    output->decision.local_selection_epoch),
                static_cast<unsigned long long>(
                    output->decision.proposal_epoch),
                static_cast<unsigned long long>(
                    output->decision.remote_selection_epoch),
                output->decision.coordination_qualified ? 1 : 0,
                output->decision.proposal_consensus_confirmed ? 1 : 0,
                output->decision.switch_superiority_evaluated ? 1 : 0,
                output->decision.switch_clearly_superior ? 1 : 0,
                output->decision.new_best_accepted ? 1 : 0,
                static_cast<unsigned>(output->decision.ownship_candidate_id),
                static_cast<unsigned>(output->decision.threat_candidate_id),
                output->decision.ad_m,
                output->decision.activation_requested ? 1 : 0,
                output->decision.command_execution_requested ? 1 : 0,
                output->decision.v4_horizon_local_gate_active ? 1 : 0,
                output->decision.v4_horizon_gate_active ? 1 : 0,
                output->decision.v4_horizon_h_worst_m,
                output->decision.formation_evaluated ? 1 : 0,
                output->decision.formation_inhibit ? 1 : 0,
                output->decision.formation_allow_new_activation ? 1 : 0,
                output->decision.formation_inhibited_threat_mask,
                output->decision.activation_just_started ? 1 : 0,
                output->decision.activation_just_ended ? 1 : 0,
                static_cast<unsigned>(output->decision.deactivation_reason));
        }
    }

    // Preserve every peer/diagnostic publication, but apply only the newest
    // local decision. Replaying a queued active->inactive or L->R sequence
    // here would issue superseded commands now that delivery can publish
    // a setpoint immediately instead of merely updating a held value.
    if (latest_control_decision && m_decision_callback) {
        m_decision_callback(*latest_control_decision);
    }

    if (m_worker.droppedInputCount() > 0 || m_worker.droppedOutputCount() > 0) {
        RCLCPP_WARN_THROTTLE(
            m_node.get_logger(), *m_node.get_clock(), 1000,
            "[maneuver-selection] queue drops: input=%llu output=%llu",
            static_cast<unsigned long long>(m_worker.droppedInputCount()),
            static_cast<unsigned long long>(m_worker.droppedOutputCount()));
    }
}

}  // namespace collision_avoidance::communication
