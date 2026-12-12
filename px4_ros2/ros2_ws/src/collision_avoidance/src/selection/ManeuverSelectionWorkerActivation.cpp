#include "ManeuverSelectionWorkerInternal.hpp"
#include <collision_avoidance/selection/ExecutionDcpa.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace collision_avoidance::selection
{
using namespace worker_detail;

std::uint32_t ManeuverSelectionWorker::selectedComponentMemberMask(
    const std::size_t aircraft_index) const noexcept
{
    if (!m_selected_component_graph
        || aircraft_index >= static_cast<std::size_t>(m_params.total_agent_count)
        || m_selected_component_count == 0) {
        return 0U;
    }

    const std::uint8_t component_id =
        m_selected_component_ids[aircraft_index];
    if (component_id >= m_selected_component_count) {
        return 0U;
    }

    std::uint32_t member_mask = 0U;
    for (int aircraft = 0; aircraft < m_params.total_agent_count; ++aircraft) {
        const std::size_t index = static_cast<std::size_t>(aircraft);
        if (m_selected_component_ids[index] == component_id) {
            member_mask |= std::uint32_t{1} << index;
        }
    }
    return member_mask;
}

std::uint32_t ManeuverSelectionWorker::selectedComponentActivationRequests(
    const std::uint32_t ownship_component_mask) const noexcept
{
    std::uint32_t requests = 0U;
    if (!m_selected_component_graph || ownship_component_mask == 0U) {
        return requests;
    }

    for (int aircraft = 0; aircraft < m_params.total_agent_count; ++aircraft) {
        if (aircraft == m_params.vehicle_id) {
            continue;
        }
        const std::size_t aircraft_index = static_cast<std::size_t>(aircraft);
        const std::uint32_t aircraft_bit = std::uint32_t{1} << aircraft_index;
        if ((ownship_component_mask & aircraft_bit) == 0U) {
            continue;
        }
        const RemoteDecisionCache & peer =
            m_remote_decision_caches[aircraft_index];
        if (peer.valid && peer.decision.coordination_qualified
            && peer.decision.activation_requested
            && peer.decision.local_activation_request_timestamp_us
                > peer.local_activation_request_consumed_through_us
            && peer.decision.local_activation_request_timestamp_us
                <= m_latest_state_timestamp_us
            && peer.decision.proposal_timestamp_us != 0
            && peer.decision.proposal_timestamp_us <= m_latest_state_timestamp_us
            && m_latest_state_timestamp_us - peer.decision.proposal_timestamp_us
                <= m_params.maximum_belief_delay_us
            && peer.decision.selected_candidate_valid_mask
                == m_selected_candidate_valid_mask
            && peer.decision.selected_candidate_ids == m_selected_candidate_ids) {
            requests |= aircraft_bit;
        }
    }
    return requests;
}

bool ManeuverSelectionWorker::buildActivationSample(
    std::uint64_t now_us,
    ManeuverActivationSample & sample,
    ManeuverSelectionDecision & decision,
    NominalIntentSet & nominal,
    const bool selected_best_only)
{
    sample = ManeuverActivationSample{};
    sample.timestamp_us = now_us;
    sample.activation_criteria_m.fill(
        std::numeric_limits<double>::quiet_NaN());
    for (auto & relative_position : sample.relative_positions_ned_m) {
        relative_position.fill(std::numeric_limits<double>::quiet_NaN());
    }
    for (auto & relative_velocity : sample.relative_velocities_ned_mps) {
        relative_velocity.fill(std::numeric_limits<double>::quiet_NaN());
    }
    if (!m_has_selected_combination || !m_ownship_candidates_complete
        || m_ownship_candidate_count == 0
        || m_selected_candidate_valid_mask
            != candidateMaskForAircraftCount(static_cast<std::size_t>(
                m_params.total_agent_count))
        || (m_selected_v4_cutover
            != (m_ownship_candidate_set_kind
                == estimation::CandidateSetKind::V4SafeControl))) {
        return false;
    }

    const auto find_candidate = [](
                                    const ExhaustiveCandidateIntentSet & candidates,
                                    std::size_t candidate_count,
                                    std::uint8_t candidate_id,
                                    std::uint64_t candidate_input_revision)
        -> const estimation::ReceivedTrajectoryIntent * {
        for (std::size_t index = 0;
             index < candidate_count; ++index) {
            if (candidates[index].candidate_id == candidate_id
                && candidates[index].candidate_input_revision
                    == candidate_input_revision) {
                return &candidates[index];
            }
        }
        return nullptr;
    };
    const std::size_t ownship_index = static_cast<std::size_t>(
        m_params.vehicle_id);
    if (!m_has_latest_state || m_latest_state_timestamp_us != now_us) {
        return false;
    }
    const ManeuverActivationStatus activation =
        m_activation_controller.status();
    // The normal activation path is unchanged. A release check also evaluates
    // the exact selected-best view that this node will monitor after release,
    // without changing the controller state or the selected command.
    const bool monitor_actual_execution = activation.active && !selected_best_only;
    const std::uint8_t ownship_candidate_id = monitor_actual_execution
        ? activation.latched_candidate_id
        : m_selected_candidate_ids[ownship_index];
    const std::uint64_t ownship_candidate_input_revision =
        monitor_actual_execution
        ? activation.latched_candidate_input_revision
        : m_selected_candidate_input_revisions[ownship_index];
    estimation::ReceivedTrajectoryIntent active_ownship_intent;
    const estimation::ReceivedTrajectoryIntent * ownship_intent = nullptr;
    if (monitor_actual_execution) {
        estimation::TrajectoryIntentPacket packet;
        if (!m_sender.buildForCandidateInput(
                now_us,
                ownship_candidate_id,
                m_recovery.stamp_us ? m_recovery.input : activation.latched_input,
                m_latest_state,
                m_latest_covariance,
                packet,
                m_selection_epoch)
            || !m_receiver.receive(packet, active_ownship_intent)) {
            return false;
        }
        ownship_intent = &active_ownship_intent;
    } else {
        ownship_intent = find_candidate(
            m_ownship_candidates,
            m_ownship_candidate_count,
            ownship_candidate_id,
            ownship_candidate_input_revision);
    }
    if (ownship_intent && ownship_intent->planning_observation_us) {
        estimation::TrajectoryIntentPacket packet;
        if (!m_sender.buildForCandidateInput(now_us, ownship_candidate_id, ownship_intent->candidate_input,
                m_latest_state, m_latest_covariance, packet, m_selection_epoch)
            || !m_receiver.receive(packet, active_ownship_intent)) return false;
        ownship_intent = &active_ownship_intent;
    }
    if (ownship_intent == nullptr) {
        return false;
    }

    // Before activation, AD is evaluated on the coordinated best tuple. Once
    // active, monitoring follows the advertised execution commands:
    // this aircraft's latch, each active peer's advertised latch, and the
    // Formation intent of every inactive peer. Release additionally checks the
    // proposed nominal transition below, not continuation of ownship avoidance.
    // Optional Formation discrimination uses the current flight vector.
    const double horizontal_speed_squared_m2ps2 =
        m_latest_state.V * m_latest_state.V
        - m_latest_state.h_dot * m_latest_state.h_dot;
    if (!std::isfinite(horizontal_speed_squared_m2ps2)) {
        return false;
    }
    IntentKinematics ownship_kinematics;
    const double horizontal_speed_mps = std::sqrt(std::max(
        0.0, horizontal_speed_squared_m2ps2));
    ownship_kinematics.position_ned = {
        m_latest_state.p_n, m_latest_state.p_e, -m_latest_state.h};
    ownship_kinematics.velocity_ned = {
        horizontal_speed_mps * std::cos(m_latest_state.psi),
        horizontal_speed_mps * std::sin(m_latest_state.psi),
        -m_latest_state.h_dot};

    sample.selected_candidate_id = ownship_candidate_id;
    sample.selected_candidate_input_revision =
        ownship_candidate_input_revision;
    sample.selected_input = ownship_intent->candidate_input;
    if (selected_best_only) {
        nominal.selected_inputs[ownship_index] = ownship_intent->candidate_input;
    }
    double minimum_ad = std::numeric_limits<double>::infinity();
    double reciprocal_cost_sum = 0.0;
    bool reciprocal_cost_defined = true;
    std::size_t evaluated_threat_count = 0;
    for (int remote_id = 0;
         remote_id < m_params.total_agent_count; ++remote_id) {
        if (remote_id == m_params.vehicle_id) {
            continue;
        }
        const std::size_t remote_index = static_cast<std::size_t>(remote_id);
        std::uint8_t remote_candidate_id =
            m_selected_candidate_ids[remote_index];
        std::uint64_t remote_candidate_input_revision =
            m_selected_candidate_input_revisions[remote_index];
        const RemoteCandidateCache * cache = &m_remote_caches[remote_index];
        const estimation::ReceivedTrajectoryIntent * remote_intent = nullptr;
        bool remote_avoidance_active = false;
        if (monitor_actual_execution) {
            const RemoteDecisionCache & peer =
                m_remote_decision_caches[remote_index];
            remote_avoidance_active = peer.valid
                && peer.decision.coordination_qualified
                && peer.decision.activation_requested
                && peer.decision.ownship_candidate_valid;
            if (remote_avoidance_active) {
                if (peer.decision.recovery_active) {
                    if (!peerRecoveryIntent(remote_index, now_us)) return false;
                    remote_intent = &m_peer_recovery_intents[remote_index];
                }
                remote_candidate_id = peer.decision.ownship_candidate_id;
                remote_candidate_input_revision =
                    peer.decision.selected_candidate_input_revisions[
                        remote_index];
            } else {
                // Monitoring our current command needs every peer's motion.
                // A missing ownship target only prevents a nominal handoff.
                buildNominalIntentSet(now_us, nominal);
                if (!nominal.peers_valid || nominal.counts[remote_index] != 1U) {
                    return false;
                }
                remote_candidate_id = kRollZeroId;
                remote_candidate_input_revision =
                    nominal.candidates[remote_index][0].candidate_input_revision;
                remote_intent = &nominal.candidates[remote_index][0];
            }
        }
        // A compact update describes just one command. Use it only when the
        // selected identity matches, and never in place of a newer full set.
        const auto & live = m_live_peer_intents[remote_index];
        if (!remote_intent && !m_selected_v4_cutover && live.valid
            && live.intent.candidate_id == remote_candidate_id
            && live.intent.candidate_input_revision == remote_candidate_input_revision
            && live.intent.source_timestamp_us <= now_us
            && (live.intent.source_timestamp_us > cache->source_timestamp_us
                || (cache->candidates[0].planning_observation_us && live.intent.source_timestamp_us == cache->source_timestamp_us))) {
            remote_intent = &live.intent;
        }
        if (remote_intent == nullptr
            && cache->count > 0 && cache->count == cache->expected_count
            && ((m_selected_v4_cutover
                    && cache->candidate_set_kind
                        == estimation::CandidateSetKind::V4SafeControl)
                || (!m_selected_v4_cutover
                    && cache->candidate_set_kind
                        == estimation::CandidateSetKind::LegacyRoll))) {
            remote_intent = find_candidate(
                cache->candidates,
                cache->count,
                remote_candidate_id,
                remote_candidate_input_revision);
        }
        if (remote_intent == nullptr) {
            cache = &m_remote_previous_caches[remote_index];
            if (cache->count > 0 && cache->count == cache->expected_count
                && ((m_selected_v4_cutover
                        && cache->candidate_set_kind
                            == estimation::CandidateSetKind::V4SafeControl)
                    || (!m_selected_v4_cutover
                        && cache->candidate_set_kind
                            == estimation::CandidateSetKind::LegacyRoll))) {
                remote_intent = find_candidate(
                    cache->candidates,
                    cache->count,
                    remote_candidate_id,
                    remote_candidate_input_revision);
            }
        }
        if (remote_intent == nullptr) {
            const RemoteSelectedIntentCache & retained =
                m_remote_selected_caches[remote_index];
            if (retained.valid
                && retained.intent.candidate_id == remote_candidate_id
                && retained.intent.candidate_input_revision
                    == remote_candidate_input_revision
                && ((m_selected_v4_cutover
                        && retained.intent.candidate_set_kind
                            == estimation::CandidateSetKind::V4SafeControl)
                    || (!m_selected_v4_cutover
                        && retained.intent.candidate_set_kind
                            == estimation::CandidateSetKind::LegacyRoll))) {
                remote_intent = &retained.intent;
            }
        }
        if (remote_intent == nullptr) {
            return false;
        }

        if (remote_intent->planning_observation_us) {
            // A newly committed ID may precede its first live curve. Predict that one
            // command from the last real peer observation, never from a future plan.
            if (!live.valid || !liveCandidate(live.intent, *remote_intent, nominal.materialized[remote_index]))
                return false;
            remote_intent = &nominal.materialized[remote_index];
        }
        CombinationEvaluation pair;
        if (!m_pair_evaluator.evaluatePair(
                now_us, *ownship_intent, *remote_intent, pair)) {
            return false;
        }
        if (selected_best_only) {
            nominal.selected_inputs[remote_index] = remote_intent->candidate_input;
        }
        if (remote_avoidance_active) {
            // Reuse the exact execution intent resolved for monitoring. No
            // second cache lookup, reconstruction or covariance propagation.
            nominal.active_peer_intents[remote_index] = remote_intent;
        }
        ++evaluated_threat_count;
        if (m_params.masd_diagnostics_enabled && !selected_best_only) {
            ManeuverBudgetTrace trace;
            trace.event = 3;
            trace.epoch = m_latest_selection_decision.local_selection_epoch;
            trace.evaluation_timestamp_us = now_us;
            trace.peer_id = remote_id;
            trace.candidate_id = ownship_candidate_id;
            trace.peer_candidate_id = remote_candidate_id;
            trace.input_revision = ownship_intent->candidate_input_revision;
            trace.peer_input_revision = remote_intent->candidate_input_revision;
            trace.source_timestamp_us = ownship_intent->source_timestamp_us;
            trace.peer_source_timestamp_us = remote_intent->source_timestamp_us;
            trace.active = monitor_actual_execution;
            trace.pmr_m = pair.ad_range_m;
            trace.masd_m = pair.masd_m;
            trace.u95_m = pair.uncertainty_margin_95_m;
            trace.ad_m = pair.ad_m;
            trace.pmr_horizon_s = pair.ad_time_offset_s;
            recordBudgetTrace(trace);
        }
        if (pair.ad_m < minimum_ad) {
            minimum_ad = pair.ad_m;
            decision.pmr_m = pair.ad_range_m;
            decision.masd_m = pair.masd_m;
            decision.communication_delay_margin_m =
                pair.communication_delay_margin_m;
            decision.threat_candidate_id = remote_candidate_id;
        }
        if (pair.ad_m < 0.0) {
            sample.unsafe_threat_mask |= std::uint32_t{1} << remote_index;
        }
        // Optional Formation discrimination uses the current pair budget.
        sample.activation_criteria_m[remote_index] = pair.masd_m;
        if (pair.reciprocal_cost_defined) {
            reciprocal_cost_sum += pair.reciprocal_cost;
        } else {
            reciprocal_cost_defined = false;
        }

        IntentKinematics remote_kinematics;
        // A cooperating peer has no local estimator state in this worker. Its
        // timestamped intent is therefore propagated to the current ownship
        // time before forming the peer's current flight vector.
        if (interpolateIntentKinematics(
                *remote_intent, now_us, remote_kinematics)
                != IntentKinematicsStatus::Valid) {
            return false;
        }
        for (std::size_t axis = 0;
             axis < ownship_kinematics.position_ned.size(); ++axis) {
            sample.relative_positions_ned_m[remote_index][axis] =
                remote_kinematics.position_ned[axis]
                - ownship_kinematics.position_ned[axis];
            sample.relative_velocities_ned_mps[remote_index][axis] =
                remote_kinematics.velocity_ned[axis]
                - ownship_kinematics.velocity_ned[axis];
        }
    }

    if (evaluated_threat_count
        != static_cast<std::size_t>(m_params.total_agent_count - 1)
        || !std::isfinite(minimum_ad)) {
        return false;
    }
    if (monitor_actual_execution && m_params.dependency_return_enabled) {
        // Keep the non-owning latch view inside this scope. AA was evaluated
        // above; evaluate the three transitions on the same time axis.
        auto &proof = nominal.evidence;
        if (!buildNominalIntentSet(now_us, nominal)) {
            proof.faults |= DependencyReturn::InvalidNominal;
        } else {
            const auto safe = [&](const auto &a, const auto &b) {
                CombinationEvaluation pair;
                if (!m_pair_evaluator.evaluatePair(now_us, a, b, pair)
                    || !std::isfinite(pair.ad_m)) {
                    proof.faults |= DependencyReturn::InvalidPair;
                    return false;
                }
                return pair.feasible && pair.ad_m >= m_params.release_margin_m;
            };
            const auto &own_nominal = nominal.candidates[ownship_index][0];
            for (int j = 0; j < m_params.total_agent_count; ++j) {
                if (j==m_params.vehicle_id) continue;
                const auto &peer_nominal = nominal.candidates[j][0];
                const auto *peer_active = nominal.active_peer_intents[j];
                const bool nn = safe(own_nominal, peer_nominal);
                const bool na = peer_active ? safe(own_nominal, *peer_active) : nn;
                const bool an = peer_active && safe(*ownship_intent, peer_nominal);
                DependencyReturn::pair(proof, j, nn, na, an);
            }
        }
    }
    if (monitor_actual_execution && m_params.joint_return_enabled) {
        // Current ownship latch against each peer returning first. The
        // temporary ownship intent is valid only within this function.
        nominal.reverse_safe = buildNominalIntentSet(now_us, nominal);
        for (int j=0; nominal.reverse_safe && j<m_params.total_agent_count; ++j) {
            if (!nominal.active_peer_intents[j]) continue;
            CombinationEvaluation mixed;
            nominal.reverse_safe = m_pair_evaluator.evaluatePair(
                now_us, *ownship_intent, nominal.candidates[j][0], mixed)
                && mixed.feasible && mixed.ad_m >= m_params.release_margin_m;
        }
    }
    sample.minimum_ad_m = minimum_ad;
    sample.valid = true;
    decision.ad_m = minimum_ad;
    decision.reciprocal_cost_sum = reciprocal_cost_defined
        ? reciprocal_cost_sum
        : std::numeric_limits<double>::quiet_NaN();
    return true;
}

// The CPA test answers whether the present flight vectors clear the entry
// budgets. The handoff test evaluates this aircraft's nominal command against
// each peer staying on its reported command OR returning at the same time.
// Neither test asks a peer to authorize release.
CpaGuardCheck ManeuverSelectionWorker::checkCpaReturn(
    std::uint64_t now_us, const ManeuverActivationStatus &active,
    const ManeuverActivationSample &sample, NominalIntentSet &nominal,
    bool new_request)
{
    CpaGuardCheck check{};
    check.stamp=now_us;
    check.episode=active.activation_timestamp_us;
    check.revision=active.latched_candidate_input_revision;
    check.current_safe=sample.valid && std::isfinite(sample.minimum_ad_m)
        && sample.minimum_ad_m>=0. && !new_request;
    using Input=CpaGuardCheck::Input;
    if (!sample.valid) return check;
    if (!nominal.valid) { check.input=Input::Nominal; return check; }
    if (!check.revision) { check.input=Input::Revision; return check; }

    const auto self=static_cast<std::size_t>(m_params.vehicle_id);
    const auto &own=nominal.candidates[self][0];
    const auto limit=2 * m_params.trajectory_refresh_period_us;
    const auto recent=[&](std::uint64_t stamp) {
        return CpaGuardReturn::fresh(now_us,stamp,limit);
    };
    if (!recent(m_latest_nominal.timestamp_us)) { check.input=Input::OwnSetpoint; return check; }
    // States at t=0 are already aligned to now_us using the last execution
    // input. Do not use the velocity of a previously forecast turn at CPA.
    using State=estimation::PredictState;
    const auto velocity=[](const State &s) {
        const double horizontal=std::sqrt(double(s.V)*s.V-double(s.h_dot)*s.h_dot);
        return CpaGuardReturn::Vector{horizontal*std::cos(double(s.psi)),
            horizontal*std::sin(double(s.psi)),-double(s.h_dot)};
    };
    const auto &a=own.cone.front().mean;
    const auto va=velocity(a);
    const auto consider=[&](const estimation::ReceivedTrajectoryIntent &other) {
        CombinationEvaluation pair;
        if (!m_pair_evaluator.evaluatePair(now_us,own,other,pair)
            || !std::isfinite(pair.ad_m)) return false;
        check.transition_ad=std::min(check.transition_ad,pair.ad_m);
        return true;
    };
    for (int j=0;j<m_params.total_agent_count;++j) {
        if (j==m_params.vehicle_id) continue;
        const auto &cache = m_remote_decision_caches[j];
        const auto &peer=cache.decision;
        const auto *executing=nominal.active_peer_intents[j];
        // The peer mode and nominal command share a decision packet. Its
        // command timestamp bounds their age without requiring the peer's
        // independent, fleet-wide nominal diagnostic to have succeeded.
        check.input=Input::PeerMode;
        if (!cache.valid || !peer.coordination_qualified
            || peer.activation_requested!=peer.command_execution_requested
            || peer.activation_requested!=(executing!=nullptr)
            || peer.activation_timestamp_us>now_us
            || peer.local_activation_request_timestamp_us>now_us) return check;
        check.input=Input::PeerSetpoint;
        if (!peer.nominal_setpoint_available || !recent(peer.nominal_setpoint_timestamp_us))
            return check;
        check.input=Input::PeerState;
        if (!recent(nominal.state_stamps[j])) return check;
        check.input=Input::PeerTrajectory;
        if (executing && !recent(executing->source_timestamp_us)) return check;
        check.input=Input::Geometry;
        const auto &other=nominal.candidates[j][0];
        const auto &b=other.cone.front().mean;
        const auto vb=velocity(b);
        const double gap=m_cpa_return.margin(check.episode,j,
            {double(b.p_n)-a.p_n,double(b.p_e)-a.p_e,double(a.h)-b.h},
            {vb[0]-va[0],vb[1]-va[1],vb[2]-va[2]});
        if (!std::isfinite(gap)) return check;
        check.cpa_margin=std::min(check.cpa_margin,gap);
        check.input=Input::Transition;
        if (!consider(other) || (executing && !consider(*executing))) return check;
    }
    check.input=Input::Complete;
    check.fresh=true;
    // Prevent an immediate return into a negative selected-tuple AD. This
    // guard does not replace the nominal-transition check above.
    ManeuverActivationSample after;
    ManeuverSelectionDecision scratch;
    if (buildActivationSample(now_us,after,scratch,nominal,true))
        check.selected_ad=after.minimum_ad_m;
    CpaGuardReturn::decide(check,m_params.release_margin_m);
    return check;
}

bool ManeuverSelectionWorker::liveCandidate(const estimation::ReceivedTrajectoryIntent & anchor,
    const estimation::ReceivedTrajectoryIntent & candidate, estimation::ReceivedTrajectoryIntent & live)
{
    estimation::TrajectoryIntentPacket packet;
    const auto & state = anchor.cone.front();
    return !anchor.planning_observation_us && m_sender.buildForCandidateInput(anchor.source_timestamp_us,
        candidate.candidate_id, candidate.candidate_input, state.mean, state.state_covariance, packet,
        anchor.selection_epoch) && m_receiver.receive(packet, live);
}

const estimation::ReceivedTrajectoryIntent * ManeuverSelectionWorker::latestPeerAnchor(
    std::size_t id) const
{
    const estimation::ReceivedTrajectoryIntent * anchor = nullptr;
    const auto consider_cache = [&anchor](const RemoteCandidateCache & cache) {
        if (cache.count == 0 || cache.count != cache.expected_count) {
            return;
        }
        for (std::size_t index = 0; index < cache.count; ++index) {
            const auto & candidate = cache.candidates[index];
            if (candidate.planning_observation_us) continue;
            if (anchor == nullptr
                || candidate.source_timestamp_us
                    > anchor->source_timestamp_us) {
                anchor = &candidate;
            }
        }
    };
    consider_cache(m_remote_caches[id]);
    consider_cache(m_remote_previous_caches[id]);
    const auto & live = m_live_peer_intents[id];
    if (live.valid && (!anchor || live.intent.source_timestamp_us > anchor->source_timestamp_us))
        anchor = &live.intent;
    return anchor;
}

// Use current flight vectors at a common timestamp. A hypothetical roll
// candidate or a nominal guidance setpoint is not a measured flight vector.
bool ManeuverSelectionWorker::peerStateAt(std::size_t id,
    const estimation::ReceivedTrajectoryIntent & source, std::uint64_t now,
    estimation::PredictState & state, estimation::PredictStateCovariance & covariance) const
{
    return m_input_storage->peers[id].resolve(source, now, m_receiver,
        m_predictor, m_uncertainty, state, covariance);
}

bool ManeuverSelectionWorker::executionDcpaClear(std::uint64_t now_us, std::uint64_t max_age_us) const
{
    const auto trace = [&](const char * reason, int id, std::uint64_t stamp = 0, double range = NAN) {
        if (m_stopped_stage_timing)
            m_stopped_stage_timing->appendExecution({now_us, stamp, reason, id, range});
    };
    const auto predict = [&](const DcpaOdometrySample & sample, const ExecutionPublication & command,
                             estimation::PredictionMeanTrajectory & path) {
        const double age_s = (now_us - command.stamp) * 1.e-6;
        const auto roll = m_predictor.rollSetpointAfter(command.roll_setpoint, command.input, age_s);
        return predictHeldPath(sample, now_us, command.input, roll, m_predictor, path);
    };

    const int self = m_params.vehicle_id;
    const auto affected = m_dcpa.affected();
    const auto & tracks = m_input_storage->dcpa_tracks;
    const auto * own = tracks.at(self, now_us, max_age_us);
    if (!affected || !own) {
        trace("own_odometry_or_episode", self);
        return false;
    }
    const auto * own_command = m_execution_commands[self].at(
        now_us, std::min(max_age_us, m_params.maximum_belief_delay_us));
    if (!own_command) {
        trace("own_command_unavailable", self);
        return false;
    }
    if (m_latest_published_input_timestamp_us > now_us)
        trace("own_command_asof", self, own_command->stamp);
    estimation::PredictionMeanTrajectory own_path, peer_path;
    if (!predict(*own, *own_command, own_path)) {
        trace("own_prediction", self);
        return false;
    }

    for (int id = 0; id < m_params.total_agent_count; ++id) {
        if (!(affected & (std::uint32_t{1} << id))) continue;
        const auto * peer = tracks.at(id, now_us, max_age_us);
        if (!peer) {
            trace("peer_odometry", id);
            return false;
        }
        const auto * peer_command = m_execution_commands[id].at(now_us, max_age_us);
        if (!peer_command) {
            trace("peer_command_unavailable", id);
            return false;
        }
        const auto oldest_us = std::min(own->sample_us, peer->sample_us);
        if (!m_dcpa.observedSinceEntry(id, oldest_us)) {
            trace("pre_entry_odometry", id);
            return false;
        }
        if (!predict(*peer, *peer_command, peer_path)) {
            trace("peer_prediction", id);
            return false;
        }
        const double distance = minimumExecutionSeparation(own_path, peer_path);
        if (!m_dcpa.distanceClear(id, now_us, oldest_us, max_age_us, distance)) {
            trace("dcpa_below_entry_or_invalid", id, peer_command->stamp, distance);
            return false;
        }
    }
    trace("dcpa_clear", self);
    return true;
}

bool ManeuverSelectionWorker::reversalPreservesSeparation(
    std::uint64_t now_us, const estimation::PredictInput & proposed) const
{
    const auto status = m_activation_controller.status();
    if (!status.active || m_recovery.stamp_us
        || status.latched_input.a_lat_cmd * proposed.a_lat_cmd >= 0.F) return true;

    const auto max_age = 2 * m_params.trajectory_refresh_period_us;
    const auto affected = m_dcpa.affected();
    const int self = m_params.vehicle_id;
    const auto predict = [&](int id, estimation::PredictionMeanTrajectory & path,
                             const estimation::PredictInput * alternative = nullptr) {
        const auto * odom = m_input_storage->dcpa_tracks.at(id, now_us, max_age);
        const auto * command = m_execution_commands[id].at(now_us, max_age);
        if (!odom || !command) return false;
        const auto roll = m_predictor.rollSetpointAfter(command->roll_setpoint, command->input,
            static_cast<double>(now_us - command->stamp) * 1.e-6);
        return predictHeldPath(*odom, now_us, alternative ? *alternative : command->input,
            roll, m_predictor, path);
    };
    estimation::PredictionMeanTrajectory held, switched, peer;
    if (!affected || !predict(self, held) || !predict(self, switched, &proposed)) return false;
    double held_min = std::numeric_limits<double>::infinity();
    double switched_min = held_min;
    for (int id = 0; id < m_params.total_agent_count; ++id) {
        if (!(affected & (std::uint32_t{1} << id))) continue;
        if (!predict(id, peer)) return false;
        const auto before = minimumExecutionSeparation(held, peer);
        const auto after = minimumExecutionSeparation(switched, peer);
        if (!std::isfinite(before) || !std::isfinite(after)) return false;
        held_min = std::min(held_min, before);
        switched_min = std::min(switched_min, after);
    }
    const bool permitted = preservesSeparationFloor(held_min, switched_min,
        m_params.evaluator_params.desired_separation_distance_m);
    if (m_stopped_stage_timing) {
        m_stopped_stage_timing->appendExecution({now_us, 0,
            permitted ? "reversal_qualified" : "reversal_below_floor", self, switched_min});
    }
    return permitted;
}

bool ManeuverSelectionWorker::dcpaClear(std::uint64_t now_us) const
{
    const auto affected = m_dcpa.affected();
    const auto max_age = 2 * m_params.trajectory_refresh_period_us;
    if (m_params.dcpa_use_execution_trajectory) return executionDcpaClear(now_us, max_age);
    if (m_params.dcpa_use_odometry) {
        return m_input_storage->dcpa_tracks.clear(m_dcpa, m_params.vehicle_id, now_us, max_age);
    }
    // acceptOwnshipBelief and prepareStateAt propagate the delayed EKF state
    // and covariance through actual input history. Check the age of that
    // publication separately from the raw observation and the peer packet.
    if (!affected || !m_has_latest_state || m_latest_state_timestamp_us != now_us
        || (!m_params.dcpa_use_compensated_belief
            && !CpaGuardReturn::fresh(now_us, m_latest_state_sample_timestamp_us, max_age))
        || m_latest_state_sample_timestamp_us != m_latest_belief_sample_timestamp_us
        || !CpaGuardReturn::fresh(now_us, m_latest_belief_timestamp_us, max_age)
        || !CpaGuardReturn::fresh(now_us, m_latest_state_sample_timestamp_us,
                                 m_params.maximum_belief_delay_us)) {
        return false;
    }
    const auto velocity = [](const estimation::PredictState & s) {
        const double horizontal = std::sqrt(double(s.V) * s.V - double(s.h_dot) * s.h_dot);
        return DcpaTermination::Vector{horizontal * std::cos(double(s.psi)),
            horizontal * std::sin(double(s.psi)), -double(s.h_dot)};
    };
    const auto & own = m_latest_state;
    const auto own_velocity = velocity(own);
    for (int j = 0; j < m_params.total_agent_count; ++j) {
        if (!(affected & (std::uint32_t{1} << j))) continue;
        const auto * anchor = latestPeerAnchor(j);
        estimation::PredictState peer{};
        estimation::PredictStateCovariance covariance{};
        if (!m_dcpa.observedSinceEntry(j, m_latest_state_sample_timestamp_us)
            || !anchor || !CpaGuardReturn::fresh(now_us, anchor->source_timestamp_us, max_age)
            || !peerStateAt(j, *anchor, now_us, peer, covariance)) {
            return false;
        }
        const auto peer_velocity = velocity(peer);
        if (!m_dcpa.pairClear(j, now_us,
                std::min(m_latest_belief_timestamp_us, anchor->source_timestamp_us),
                max_age,
                {double(peer.p_n) - own.p_n, double(peer.p_e) - own.p_e, double(own.h) - peer.h},
                {peer_velocity[0] - own_velocity[0], peer_velocity[1] - own_velocity[1],
                 peer_velocity[2] - own_velocity[2]})) {
            return false;
        }
    }
    return true;
}

// Recovery accelerations are continuous. Rebuild the announced command from
// the most recent aligned state rather than substituting its fallback roll ID.
bool ManeuverSelectionWorker::peerRecoveryIntent(std::size_t id, std::uint64_t now_us)
{
    const auto & report = m_remote_decision_caches[id].decision;
    const auto * anchor = latestPeerAnchor(id);
    const auto age = 2 * m_params.trajectory_refresh_period_us;
    estimation::PredictState state{};
    estimation::PredictStateCovariance covariance{};
    estimation::TrajectoryIntentPacket packet;
    return report.command_execution_requested && anchor
        && CpaGuardReturn::fresh(now_us, report.recovery_timestamp_us, age)
        && CpaGuardReturn::fresh(now_us, anchor->source_timestamp_us, age)
        && peerStateAt(id, *anchor, now_us, state, covariance)
        && m_sender.buildForCandidateInput(now_us, report.ownship_candidate_id,
            report.recovery_input, state, covariance, packet, m_selection_epoch)
        && m_receiver.receive(packet, m_peer_recovery_intents[id]);
}

bool ManeuverSelectionWorker::recoveryCommand(
    std::uint64_t now_us, const NominalIntentSet & nominal,
    const estimation::PredictInput & latch, estimation::PredictInput & out,
    bool hold_only, RecoveryTrace & trace, const estimation::PredictInput * published_transition_input,
    const estimation::PredictInput *paired_input, bool check_unilateral_nominal)
{
    const auto reject = [&](const char * reason, int peer = -1) {
        trace.reason = reason;
        trace.peer = peer;
        return false;
    };
    if (nominal.peer_error) return reject(nominal.peer_error, nominal.failed_peer);
    if (!nominal.peers_valid || (!hold_only && !nominal.valid) || !m_dcpa.affected())
        return reject("incomplete_intents");
    const auto period = m_params.trajectory_refresh_period_us;
    const auto & own = m_latest_state;
    using State = estimation::PredictState;
    using Vec = DcpaTermination::Vector;
    const auto velocity = [](const State & x) {
        const double v = std::sqrt(double(x.V)*x.V - double(x.h_dot)*x.h_dot);
        return Vec{v*std::cos(double(x.psi)), v*std::sin(double(x.psi)), -double(x.h_dot)};
    };
    const auto separation = [&](const State & a, const State & b) {
        const auto va = velocity(a), vb = velocity(b);
        return CpaGuardReturn::closest(
            {double(b.p_n)-a.p_n, double(b.p_e)-a.p_e, double(a.h)-b.h},
            {vb[0]-va[0], vb[1]-va[1], vb[2]-va[2]});
    };

    // A late status can never authorize a step or a handoff. One silent
    // nominal peer may instead be covered by an independent odometry check
    // and a forecast of every advertised maneuver for the unchanged input.
    int delayed_peer = -1;
    double smallest = std::numeric_limits<double>::infinity();
    float course = 0.F;
    for (int j = 0; j < m_params.total_agent_count; ++j) {
        if (j == m_params.vehicle_id) continue;
        const auto & report = m_remote_decision_caches[j].decision;
        const auto stamp = report.recovery_timestamp_us;
        if (stamp > now_us) return reject("future_report", j);
        if (!CpaGuardReturn::fresh(now_us, stamp, 2*period)) {
            if (!m_params.recovery_report_gap_hold || !hold_only || !nominal.valid
                || delayed_peer >= 0
                || report.activation_requested || report.recovery_active
                || !CpaGuardReturn::fresh(now_us, stamp, 3*period)
                || !CpaGuardReturn::fresh(stamp, report.nominal_setpoint_timestamp_us, 2*period))
                return reject("stale_report", j);
            delayed_peer = j;
        }
        const auto state_limit = (j == delayed_peer ? 3 : 2) * period;
        if (!CpaGuardReturn::fresh(now_us, nominal.state_stamps[j], state_limit))
            return reject("peer_state_age", j);
        if (!m_remote_decision_caches[j].valid || !report.coordination_qualified
            || report.activation_timestamp_us > now_us || report.local_activation_request_timestamp_us > now_us
            || report.activation_requested != report.command_execution_requested
            || report.activation_requested != (nominal.active_peer_intents[j] != nullptr)) {
            return reject("peer_mode", j);
        }
        const auto & peer = nominal.candidates[j][0].cone.front().mean;
        const double distance = separation(own, peer);
        if (!std::isfinite(distance)) return reject("peer_geometry", j);
        if (distance < smallest) {
            smallest = distance;
            course = peer.psi;
        }
    }
    // Both forecasts rebuild the command trajectory from the current Belief.
    // A previous pass never substitutes for an up-to-date safety check.
    const auto certify = [&](const estimation::PredictInput & command) {
        estimation::TrajectoryIntentPacket packet;
        estimation::ReceivedTrajectoryIntent proposal;
        if (!m_sender.buildForCandidateInput(now_us, kRollZeroId, command, own,
                m_latest_covariance, packet, m_selection_epoch)
            || !m_receiver.receive(packet, proposal)) return reject("forecast");

        // Check full-horizon AD and next-tick DCPA for both peer transitions.
        const float dt = static_cast<float>(period) * 1.e-6F;
        const auto next = m_predictor.stepRK4(own, command, dt);
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            if (j == m_params.vehicle_id) continue;
            const auto & peer = nominal.candidates[j][0];
            DcpaTermination::Budgets budgets{};
            const auto clear = [&](const estimation::ReceivedTrajectoryIntent & motion) {
                CombinationEvaluation pair;
                if (!m_pair_evaluator.evaluatePair(now_us, proposal, motion, pair)
                    || !std::isfinite(pair.ad_m)) return reject("pair_evaluation", j);
                if (!pair.feasible || pair.ad_m < m_params.release_margin_m)
                    return reject(&motion == &peer ? "nominal_ad" :
                        j == delayed_peer ? "hold_peer_ad" : "active_ad", j);
                if (j == delayed_peer) {
                    if (!std::isfinite(pair.masd_m) || pair.masd_m <= 0.)
                        return reject("hold_peer_budget", j);
                    budgets[j] = std::max(budgets[j], pair.masd_m);
                }
                if (!(m_dcpa.affected() & (std::uint32_t{1} << j))) return true;
                const auto other = m_predictor.stepRK4(peer.cone.front().mean,
                                                        motion.candidate_input, dt);
                const auto va = velocity(next), vb = velocity(other);
                return m_dcpa.pairClear(j, now_us,
                    std::min(m_latest_belief_timestamp_us, nominal.state_stamps[j]),
                    (j == delayed_peer ? 3 : 2)*period,
                    {double(other.p_n)-next.p_n, double(other.p_e)-next.p_e,
                               double(next.h)-other.h},
                    {vb[0]-va[0], vb[1]-va[1], vb[2]-va[2]}) || reject("next_dcpa", j);
            };
            const auto * active = nominal.active_peer_intents[j];
            if (!clear(nominal.returnIntent(j)) || (active && !clear(*active))) return false;
            if (nominal.paired_peer == j && nominal.paired_fallback
                && (!clear(*nominal.paired_fallback) || (check_unilateral_nominal && !clear(peer)))) return false;
            if (j != delayed_peer) continue;

            // Never infer continued nominal flight from a silent peer. Align
            // the last published input and each roll alternative to this
            // decision instant. This is a fixed validation set, not a search.
            const auto & set = m_remote_caches[j];
            const auto * anchor = latestPeerAnchor(j);
            estimation::PredictState state{};
            estimation::PredictStateCovariance covariance{};
            if (!anchor || !anchor->source_execution_input_available
                || set.source_timestamp_us != nominal.state_stamps[j]
                || set.candidate_set_kind != estimation::CandidateSetKind::LegacyRoll
                || set.count != kExhaustiveCandidatesPerAircraft || set.count != set.expected_count
                || !CpaGuardReturn::fresh(now_us, m_latest_belief_timestamp_us, 2*period)
                || !peerStateAt(j, *anchor, now_us, state, covariance))
                return reject("hold_peer_inputs", j);
            for (std::size_t k = 0; k <= set.count; ++k) {
                const auto & input = k == set.count ? anchor->source_execution_input
                                                    : set.candidates[k].candidate_input;
                estimation::ReceivedTrajectoryIntent alternative;
                if (!m_sender.buildForCandidateInput(now_us, kRollZeroId, input,
                        state, covariance, packet, m_selection_epoch)
                    || !m_receiver.receive(packet, alternative))
                    return reject("hold_peer_forecast", j);
                if (!clear(alternative)) return false;
            }
            // Also cover peers outside the original threat mask. Both
            // independent measurements must postdate the delayed report.
            DcpaTermination observed;
            observed.addThreats(m_remote_decision_caches[j].decision.recovery_timestamp_us,
                std::uint32_t{1} << j, budgets);
            if (!m_input_storage->dcpa_tracks.clear(observed, m_params.vehicle_id, now_us, period))
                return reject("hold_odometry", j);
            trace.reason = "report_gap";
            trace.peer = j;
        }
        return true;
    };
    if (paired_input) {
        if (!certify(*paired_input)) return false;
        out=*paired_input;
        return true;
    }
    if (hold_only) {
        if (!m_recovery.mayRecheckHold(latch, now_us, period)) return reject("hold_unavailable");
        if (!certify(m_recovery.input)) return false;
        out = m_recovery.input;
        return true;
    }
    if (usesNominalTarget(m_params.recovery_mode)) {
        const auto & target = nominal.candidates[m_params.vehicle_id][0].candidate_input;
        return m_recovery.stepTowardNominal(latch, target.a_lat_cmd, now_us, period,
            m_params.predictor_params, m_params.gravity_mps2, certify, out, m_params.recovery_mode,
            published_transition_input);
    }
    return m_recovery.propose(m_params.recovery_mode, own, course, latch, now_us,
               period, m_params.predictor_params, m_params.gravity_mps2, out)
        && certify(out);
}

bool ManeuverSelectionWorker::buildNominalIntentSet(
    std::uint64_t now_us,
    NominalIntentSet & nominal)
{
    if (nominal.attempted) {
        return nominal.valid;
    }
    nominal.attempted = true;
    if (!m_has_latest_state) return false;

    auto & candidate_sets = nominal.candidates;
    auto & candidate_counts = nominal.counts;
    estimation::PredictInput ownship_input{};
    const bool own_available = m_has_latest_nominal && nominalPredictInput(
        m_latest_nominal, now_us, ownNominalAgeLimit(), ownship_input);

    const auto build_intent = [this](
                                  std::uint64_t source_timestamp_us,
                                  const estimation::PredictInput & input,
                                  const estimation::PredictState & state,
                                  const estimation::PredictStateCovariance
                                      & covariance,
                                  estimation::ReceivedTrajectoryIntent
                                      & received) {
        estimation::TrajectoryIntentPacket packet;
        if (!m_sender.buildForCandidateInput(
                source_timestamp_us,
                kRollZeroId,
                input,
                state,
                covariance,
                packet,
                m_selection_epoch)) {
            return false;
        }
        packet.candidate_set_size = 1;
        packet.candidate_set_kind =
            estimation::CandidateSetKind::LegacyRoll;
        return m_receiver.receive(packet, received);
    };

    const std::size_t ownship_index = static_cast<std::size_t>(
        m_params.vehicle_id);
    const bool own_ready = own_available && build_intent(m_latest_state_timestamp_us,
        ownship_input, m_latest_state, m_latest_covariance, candidate_sets[ownship_index][0]);
    if (own_ready) {
        candidate_counts[ownship_index] = 1;
    } else if (!usesNominalTarget(m_params.recovery_mode) || !m_recovery.stamp_us) {
        return false;
    }

    for (int aircraft = 0;
         aircraft < m_params.total_agent_count; ++aircraft) {
        if (aircraft == m_params.vehicle_id) {
            continue;
        }
        const std::size_t aircraft_index = static_cast<std::size_t>(aircraft);
        const RemoteDecisionCache & decision_cache =
            m_remote_decision_caches[aircraft_index];
        const auto unavailable = [&](const char * reason) {
            nominal.peer_error = reason;
            nominal.failed_peer = aircraft;
            return false;
        };
        if (!decision_cache.valid) return unavailable("missing_peer");
        const ManeuverSelectionPeerDecision & peer = decision_cache.decision;
        ManeuverSelectionNominalSetpointSnapshot peer_nominal;
        peer_nominal.timestamp_us = peer.nominal_setpoint_timestamp_us;
        peer_nominal.ground_speed_command_mps =
            peer.nominal_ground_speed_command_mps;
        peer_nominal.altitude_command_m = peer.nominal_altitude_command_m;
        peer_nominal.lateral_acceleration_px4_mps2 =
            peer.nominal_lateral_acceleration_mps2;
        peer_nominal.valid = peer.nominal_setpoint_available;
        estimation::PredictInput peer_input{};
        if (!nominalPredictInput(
                peer_nominal,
                now_us,
                m_params.v4_maximum_nominal_age_us,
                peer_input)) {
            return unavailable(peer_nominal.timestamp_us > now_us ? "future_peer_target" : "peer_target");
        }

        const auto * anchor = latestPeerAnchor(aircraft_index);
        estimation::PredictState current_state{};
        estimation::PredictStateCovariance current_covariance{};
        if (anchor == nullptr
            || anchor->source_timestamp_us > now_us
            || now_us - anchor->source_timestamp_us > m_params.maximum_belief_delay_us
            || !peerStateAt(aircraft_index, *anchor, now_us, current_state, current_covariance)
            || !build_intent(
                now_us,
                peer_input,
                current_state,
                current_covariance,
                candidate_sets[aircraft_index][0])) {
            return unavailable(anchor && anchor->source_timestamp_us > now_us
                ? "future_peer_state" : "peer_prediction");
        }
        nominal.state_stamps[aircraft_index] = anchor->source_timestamp_us;
        candidate_counts[aircraft_index] = 1;
    }

    nominal.peers_valid = true;
    nominal.valid = own_ready;
    return nominal.valid;
}

ManeuverSelectionWorker::ReturnSafetyEvaluation
ManeuverSelectionWorker::evaluateReturnSafety(
    std::uint64_t now_us,
    const bool check_ownship_transition,
    NominalIntentSet & nominal)
{
    ReturnSafetyEvaluation result;
    if (!buildNominalIntentSet(now_us, nominal)) {
        return result;
    }

    JointManeuverEvaluation nominal_evaluation;
    if (!m_joint_evaluator.evaluate(
            now_us,
            nominal.candidates,
            nominal.counts,
            static_cast<std::size_t>(m_params.total_agent_count),
            nominal_evaluation)
        || !nominal_evaluation.has_best) {
        return result;
    }
    result.all_nominal = nominal_evaluation.combinations[
        nominal_evaluation.best_combination_index];
    // A return already blocked by the joint nominal rollout needs no mixed
    // comparisons. Keep its nominal result available for peer confirmation.
    if (!result.all_nominal.valid || !result.all_nominal.all_pairs_feasible
        || result.all_nominal.minimum_ad_m < m_params.release_margin_m
        || !check_ownship_transition) {
        return result;
    }

    const std::size_t ownship_index = static_cast<std::size_t>(m_params.vehicle_id);
    for (const auto * peer_intent : nominal.active_peer_intents) {
        if (peer_intent == nullptr) {
            continue; // Inactive peers are covered by the all-nominal rollout.
        }
        CombinationEvaluation transition_pair;
        if (!m_pair_evaluator.evaluatePair(
                now_us, nominal.candidates[ownship_index][0],
                *peer_intent, transition_pair) || !transition_pair.feasible
            || transition_pair.ad_m < m_params.release_margin_m) {
            return result;
        }
    }
    result.safe_to_return = true;
    return result;
}

// Predict the specified AMAC monitor frame without advancing the real controller,
// changing the committed maneuver tuple, or consuming any peer requests.
bool ManeuverSelectionWorker::evaluateProjectedActivation(
    std::uint64_t now_us, std::uint64_t dt_us, const NominalIntentSet & nominal,
    ReturnMargins &margins, bool can_request, double margin_m)
{
    if (!dt_us || now_us > std::numeric_limits<std::uint64_t>::max() - dt_us) {
        return false;
    }
    const auto next_us = now_us + dt_us;
    using Intent = estimation::ReceivedTrajectoryIntent;
    const auto project = [&](std::size_t id, const estimation::PredictInput & command,
                             Intent & selected) {
        // Each nominal intent starts at the common evaluation time. Advance
        // under the command that would actually run before the next check.
        const auto & initial = nominal.candidates[id][0].cone.front();
        auto state = initial.mean;
        auto covariance = initial.state_covariance;
        estimation::TrajectoryIntentPacket packet;
        // Use the same integration steps as consecutive monitor frames.
        for (auto remaining = dt_us; remaining > 0;) {
            const auto step = std::min(remaining, m_params.trajectory_refresh_period_us);
            if (!m_uncertainty.compensateFusionHorizonDelay(
                    m_predictor, command, static_cast<float>(step) * 1.e-6F, state, covariance)) return false;
            remaining -= step;
        }
        return m_sender.buildForCandidateInput(
                   next_us, m_selected_candidate_ids[id], nominal.selected_inputs[id],
                   state, covariance, packet, m_selection_epoch)
            && m_receiver.receive(packet, selected);
    };
    const auto self = static_cast<std::size_t>(m_params.vehicle_id);
    Intent own;
    if (!project(self, nominal.candidates[self][0].candidate_input, own)) {
        return false;
    }
    for (int j = 0; j < m_params.total_agent_count; ++j) {
        if (j == m_params.vehicle_id) continue;
        const auto evaluate = [&](const Intent & motion, double &ad) {
            Intent peer;
            CombinationEvaluation pair;
            if (!project(j, motion.candidate_input, peer)
                || !m_pair_evaluator.evaluatePair(next_us, own, peer, pair)
                || !std::isfinite(pair.ad_m)) {
                return false;
            }
            ad = pair.ad_m;
            return true;
        };
        const auto * active = nominal.active_peer_intents[j];
        double nominal_ad{}, active_ad = std::numeric_limits<double>::infinity();
        if (!evaluate(nominal.returnIntent(j), nominal_ad) || (active && !evaluate(*active, active_ad)))
            return false;
        if (nominal.paired_peer == j && nominal.paired_fallback) {
            double backup{};
            if (!evaluate(*nominal.paired_fallback,backup)) return false;
            active_ad = std::min(active_ad,backup);
        }
        const bool fresh_active = can_request && active && CpaGuardReturn::fresh(now_us,
            m_remote_decision_caches[j].decision.recovery_timestamp_us, 2 * m_params.trajectory_refresh_period_us);
        margins.pair(j, nominal_ad, active_ad, fresh_active, margin_m);
    }
    return true;
}

// Evaluate only pairs containing this aircraft. A peer may keep avoiding
// or return concurrently. Neither case requires a vote on unrelated pairs.
bool ManeuverSelectionWorker::checkOwnshipReturn(
    std::uint64_t now_us, NominalIntentSet & nominal,
    ManeuverSelectionDecision & decision, std::uint32_t &wanted)
{
    if (!buildNominalIntentSet(now_us, nominal)) return false;
    const auto self = static_cast<std::size_t>(m_params.vehicle_id);
    const auto & own = nominal.candidates[self][0];
    ReturnMargins margins;
    auto &minimum = margins.minimum;
    const bool can_request = (m_params.return_permission_enabled || m_params.paired_recovery_enabled) && decision.cpa_clear;
    const auto consider = [&](const estimation::ReceivedTrajectoryIntent & peer, double &ad) {
        CombinationEvaluation pair;
        if (!m_pair_evaluator.evaluatePair(now_us, own, peer, pair)
            || !std::isfinite(pair.ad_m)) return false;
        ad = pair.ad_m;
        return true;
    };
    for (int j = 0; j < m_params.total_agent_count; ++j) {
        if (j == m_params.vehicle_id) continue;
        const auto & cache = m_remote_decision_caches[j];
        const auto & peer = cache.decision;
        const auto * active = nominal.active_peer_intents[j];
        // An execution report outside the normal window cannot count
        // toward the release dwell, even when the nominal targets are valid.
        if (m_params.recovery_report_gap_hold
            && !CpaGuardReturn::fresh(now_us, peer.recovery_timestamp_us,
                                     2 * m_params.trajectory_refresh_period_us)) return false;
        double nominal_ad{}, active_ad = std::numeric_limits<double>::infinity();
        if (!cache.valid || !peer.coordination_qualified
            || peer.activation_requested != peer.command_execution_requested
            || peer.activation_requested != (active != nullptr)
            || peer.activation_timestamp_us > now_us
            || peer.local_activation_request_timestamp_us > now_us
            || !consider(nominal.returnIntent(j), nominal_ad)
            || (active && !consider(*active, active_ad))) {
            return false;
        }
        if (nominal.paired_peer == j && nominal.paired_fallback) {
            double backup{};
            if (!consider(*nominal.paired_fallback,backup)) return false;
            active_ad = std::min(active_ad,backup);
        }
        const bool fresh_active = can_request && active && CpaGuardReturn::fresh(now_us,
            m_remote_decision_caches[j].decision.recovery_timestamp_us, 2 * m_params.trajectory_refresh_period_us);
        margins.pair(j, nominal_ad, active_ad, fresh_active, m_params.release_margin_m);
    }
    if (!std::isfinite(minimum)) return false;
    const auto clear = [&](double ad) {
        return ad > 0.0 && ad >= m_params.release_margin_m;
    };
    const auto permitted_minimum = [&](const ReturnMargins &assessment, std::uint64_t minimum_hold_us = 0) {
        double ad = assessment.minimum;
        if (!assessment.needs) return ad;
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            if (!(assessment.needs & (1U << j))) continue;
            if (!m_return_permission.granted(self, j, now_us, m_params.trajectory_refresh_period_us,
                    m_activation_controller.status().activation_timestamp_us,
                    m_remote_decision_caches[j].decision.activation_timestamp_us, minimum_hold_us))
                ad = std::min(ad, assessment.conditional[j]);
        }
        return ad;
    };
    const auto publish = [&](double ad) {
        decision.post_release_evaluated = true;
        decision.post_release_evaluation_timestamp_us = now_us;
        decision.post_release_minimum_ad_m = ad;
        decision.post_release_safe = clear(ad);
        return decision.post_release_safe;
    };

    // If the actual handoff already failed, a missing hypothetical input must
    // not turn that completed negative evaluation into an unavailable result.
    const double current = permitted_minimum(margins);
    if (clear(minimum)) {
        ManeuverActivationSample after;
        ManeuverSelectionDecision scratch;
        if (!buildActivationSample(now_us, after, scratch, nominal, true)) {
            if (!clear(current)) publish(current);
            return false;
        }
        minimum = std::min(minimum, after.minimum_ad_m);
        if (clear(minimum) && !evaluateProjectedActivation(now_us, m_params.trajectory_refresh_period_us,
                nominal, margins, can_request, m_params.release_margin_m)) {
            if (!clear(current)) publish(current);
            return false;
        }
    }
    if (clear(minimum)) wanted = margins.needs;
    const double nominal_margin = clear(current) ? permitted_minimum(margins) : current;
    if (m_params.rejoin_monitor_guard_enabled && decision.cpa_clear && clear(nominal_margin)
        && m_next_candidate_refresh_timestamp_us > now_us) {
        const auto offset = m_next_candidate_refresh_timestamp_us - now_us;
        if (offset > m_params.trajectory_refresh_period_us) {
            // After holding nominal to the next selection epoch, would the
            // current committed tuple already trigger emergency intervention?
            ReturnMargins checkpoint;
            if (!evaluateProjectedActivation(now_us, offset, nominal, checkpoint, can_request, 0.))
                return false;
            const double projected_ad = permitted_minimum(checkpoint, offset);
            if (projected_ad < 0.) return publish(projected_ad);
        }
    }
    return publish(nominal_margin);
}

void ManeuverSelectionWorker::applyFormationActivationGate(
    const std::uint64_t now_us,
    const bool nominal_safe,
    ManeuverActivationSample & sample,
    ManeuverSelectionDecision & decision)
{
    sample.allow_new_activation = true;
    decision.formation_evaluated = false;
    decision.formation_inhibit = false;
    decision.formation_allow_new_activation = true;
    decision.formation_inhibited_threat_mask = 0U;
    if (!m_formation_discriminator.has_value() || !sample.valid) {
        return;
    }

    const double horizontal_speed_mps = std::sqrt(std::max(
        0.0F,
        m_latest_state.V * m_latest_state.V
            - m_latest_state.h_dot * m_latest_state.h_dot));
    formation::FormationKinematicState ownship;
    ownship.position_ned_m = {
        m_latest_state.p_n, m_latest_state.p_e, -m_latest_state.h};
    ownship.velocity_ned_mps = {
        horizontal_speed_mps * std::cos(m_latest_state.psi),
        horizontal_speed_mps * std::sin(m_latest_state.psi),
        -m_latest_state.h_dot};
    ownship.timestamp_s = static_cast<double>(now_us) * 1.0e-6;
    ownship.valid = true;

    std::vector<formation::FormationResult> results;
    std::vector<std::uint32_t> collision_relevant_threat_ids;
    results.reserve(static_cast<std::size_t>(m_params.total_agent_count - 1));
    collision_relevant_threat_ids.reserve(results.capacity());
    const std::uint32_t original_unsafe_threat_mask =
        sample.unsafe_threat_mask;
    for (int remote_id = 0;
         remote_id < m_params.total_agent_count; ++remote_id) {
        if (remote_id == m_params.vehicle_id) {
            continue;
        }
        const std::size_t remote_index = static_cast<std::size_t>(remote_id);
        formation::FormationKinematicState threat;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            threat.position_ned_m[axis] = ownship.position_ned_m[axis]
                + sample.relative_positions_ned_m[remote_index][axis];
            threat.velocity_ned_mps[axis] = ownship.velocity_ned_mps[axis]
                + sample.relative_velocities_ned_mps[remote_index][axis];
        }
        threat.timestamp_s = ownship.timestamp_s;
        threat.valid = true;

        formation::FormationUpdateInput input;
        input.threat_id = static_cast<std::uint32_t>(remote_id);
        input.evaluation_timestamp_s = ownship.timestamp_s;
        input.ownship = ownship;
        input.threat = threat;
        if (m_params.formation_clearance_table) {
            input.lookup_reserve_m = sample.activation_criteria_m[remote_index];
            input.pair_target_m = m_params.formation_target_separation_m;
        }
        const auto result = m_formation_discriminator->update(input);
        results.push_back(result);

        const std::uint32_t threat_bit = std::uint32_t{1} << remote_index;
        if ((original_unsafe_threat_mask & threat_bit) == 0U) {
            continue;
        }
        collision_relevant_threat_ids.push_back(
            static_cast<std::uint32_t>(remote_id));
        const double hard_safety_budget_m =
            sample.activation_criteria_m[remote_index];
        double current_separation_squared_m2 = 0.0;
        for (const double component :
             sample.relative_positions_ned_m[remote_index]) {
            current_separation_squared_m2 += component * component;
        }
        const double current_separation_m = std::sqrt(
            current_separation_squared_m2);
        if ((!m_params.formation_clearance_table || nominal_safe)
            && result.formation_inhibit && result.timestamp_valid
            && result.geometry_valid
            && formationSpacingCompatible(
                m_params.formation_target_separation_m,
                current_separation_m,
                hard_safety_budget_m)) {
            decision.formation_inhibited_threat_mask |= threat_bit;
        }
    }
    decision.formation_evaluated = true;

    // Formation is strictly a new-activation exemption. Once avoidance is
    // active, keep the complete AD-derived unsafe mask for risk monitoring.
    if (m_activation_controller.status().active) {
        return;
    }

    // A table classification alone cannot overrule an unsafe or missing rollout.
    if (m_params.formation_clearance_table && !nominal_safe) {
        return;
    }
    if (m_params.formation_aggregation_policy
            == formation::FormationAggregationPolicy::
                PerThreatExemptionOnly) {
        sample.unsafe_threat_mask &=
            ~decision.formation_inhibited_threat_mask;
        sample.allow_new_activation = sample.unsafe_threat_mask != 0U
            || original_unsafe_threat_mask == 0U;
    } else {
        const auto aggregation = formation::FormationInhibitAggregator::
            aggregate(
                results,
                collision_relevant_threat_ids,
                m_params.formation_aggregation_policy);
        sample.allow_new_activation = aggregation.allow_new_activation;
    }
    decision.formation_allow_new_activation = sample.allow_new_activation;
    decision.formation_inhibit = !sample.allow_new_activation;
}

void ManeuverSelectionWorker::updateActivationState(
    std::uint64_t now_us,
    bool force_decision_output,
    ManeuverSelectionWorkerOutput & output)
{
    if (!m_has_selected_combination) {
        return;
    }
    if (!force_decision_output
        && now_us <= m_last_activation_monitor_timestamp_us) {
        return;
    }
    m_last_activation_monitor_timestamp_us = now_us;

    if (m_params.execution_policy == ManeuverExecutionPolicy::ContinuousV4
        || m_params.execution_policy
            == ManeuverExecutionPolicy::HorizonGatedV4) {
        // Continuous V4 has no AMAC activation/latch state. Keeping these
        // semantics separate allows the coordinated V4 tuple to be refreshed
        // instead of being frozen for the AMAC active duration.
        m_activation_controller.reset();
        m_return_barrier.reset();
        m_dependency_return.reset();
        m_pair_offer = {};
        m_pair_grant = {};
        m_pair_received = {};
        m_cpa_return = {};
        m_dcpa = {};
        m_recovery = {};
        m_recovery_reentry = {};
        m_latest_selection_decision.recovery_active = false;
        m_latest_selection_decision.recovery_timestamp_us = 0;
        m_latest_selection_decision.cpa_clear = false;
        m_local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.activation_requested = false;
        m_latest_selection_decision.activation_just_started = false;
        m_latest_selection_decision.activation_just_ended = false;
        m_latest_selection_decision.activation_timestamp_us = 0;
        m_latest_selection_decision.local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.deactivation_reason =
            ManeuverDeactivationReason::None;
        if (m_params.execution_policy
                == ManeuverExecutionPolicy::HorizonGatedV4
            && m_v4_horizon_gate_active && m_v4_horizon_latch_valid) {
            m_latest_selection_decision.ownship_candidate_id =
                m_v4_horizon_latched_candidate_id;
            m_latest_selection_decision.ownship_input =
                m_v4_horizon_latched_input;
            m_current_best_id = m_v4_horizon_latched_candidate_id;
        }
        if (force_decision_output) {
            output.decision = m_latest_selection_decision;
            output.has_decision = true;
        }
        return;
    }

    if (v4CutoverMode() && !m_selected_v4_cutover) {
        m_activation_controller.reset();
        m_return_barrier.reset();
        m_dependency_return.reset();
        m_pair_offer = {};
        m_pair_grant = {};
        m_pair_received = {};
        m_cpa_return = {};
        m_dcpa = {};
        m_recovery = {};
        m_recovery_reentry = {};
        m_latest_selection_decision.recovery_active = false;
        m_latest_selection_decision.recovery_timestamp_us = 0;
        m_latest_selection_decision.cpa_clear = false;
        m_local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.activation_requested = false;
        m_latest_selection_decision.activation_just_started = false;
        m_latest_selection_decision.activation_just_ended = false;
        m_latest_selection_decision.activation_timestamp_us = 0;
        m_latest_selection_decision.local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.deactivation_reason =
            ManeuverDeactivationReason::None;
        if (force_decision_output) {
            output.decision = m_latest_selection_decision;
            output.has_decision = true;
        }
        return;
    }

    if (!m_activation_enabled.load(std::memory_order_acquire)) {
        m_activation_controller.reset();
        m_return_barrier.reset();
        m_dependency_return.reset();
        m_pair_offer = {};
        m_pair_grant = {};
        m_pair_received = {};
        m_cpa_return = {};
        m_dcpa = {};
        m_recovery = {};
        m_recovery_reentry = {};
        m_latest_selection_decision.recovery_active = false;
        m_latest_selection_decision.recovery_timestamp_us = 0;
        m_latest_selection_decision.cpa_clear = false;
        m_local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.activation_requested = false;
        m_latest_selection_decision.activation_just_started = false;
        m_latest_selection_decision.activation_just_ended = false;
        m_latest_selection_decision.activation_timestamp_us = 0;
        m_latest_selection_decision.local_activation_request_timestamp_us = 0;
        m_latest_selection_decision.deactivation_reason =
            ManeuverDeactivationReason::None;
        if (force_decision_output) {
            output.decision = m_latest_selection_decision;
            output.has_decision = true;
        }
        return;
    }

    ManeuverSelectionDecision decision = m_latest_selection_decision;
    decision.new_best_accepted = force_decision_output
        && decision.new_best_accepted;
    decision.previous_best_retained = !decision.new_best_accepted;
    decision.activation_just_started = false;
    decision.activation_just_ended = false;
    decision.deactivation_reason = ManeuverDeactivationReason::None;
    estimation::PredictInput nominal_input{};
    decision.nominal_setpoint_available = m_has_latest_nominal
        && nominalPredictInput(
            m_latest_nominal,
            now_us,
            ownNominalAgeLimit(),
            nominal_input);
    decision.nominal_setpoint_timestamp_us = m_has_latest_nominal
        ? m_latest_nominal.timestamp_us : 0;
    decision.nominal_ground_speed_command_mps =
        decision.nominal_setpoint_available
        ? nominal_input.V_cmd : std::numeric_limits<double>::quiet_NaN();
    decision.nominal_altitude_command_m =
        decision.nominal_setpoint_available
        ? nominal_input.h_cmd : std::numeric_limits<double>::quiet_NaN();
    decision.nominal_lateral_acceleration_mps2 =
        decision.nominal_setpoint_available
        ? nominal_input.a_lat_cmd : std::numeric_limits<double>::quiet_NaN();
    // Never carry a positive result across a failed or incomplete update.
    decision.post_release_evaluated = false;
    decision.post_release_safe = false;
    decision.post_release_minimum_ad_m = std::numeric_limits<double>::quiet_NaN();
    decision.post_release_evaluation_timestamp_us = 0;
    decision.post_release_peer_confirmed = false;

    for (auto & peer : m_input_storage->peers) peer.beginPass();
    NominalIntentSet nominal;
    ManeuverActivationSample sample;
    const ExecutionPublication * handoff_publication = nullptr;
    std::optional<PairedSlot> paired;
    const bool sample_valid = buildActivationSample(now_us, sample, decision, nominal);
    sample.valid = sample_valid;
    const ManeuverActivationStatus activation_before_rollup =
        m_activation_controller.status();
    const bool individual_return = !m_params.joint_return_enabled
        && !m_params.dependency_return_enabled && !m_params.cpa_guard_return_enabled;
    // The optional joint policies and the inactive formation gate still use
    // the all-nominal evaluation. It cannot veto an individual handoff.
    ReturnSafetyEvaluation return_safety;
    if (!individual_return || !activation_before_rollup.active) {
        return_safety = evaluateReturnSafety(
            now_us, sample.valid && activation_before_rollup.active
                && m_params.joint_return_enabled, nominal);
    }
    const auto & post_release_evaluation = return_safety.all_nominal;
    const bool nominal_safe = post_release_evaluation.valid
        && post_release_evaluation.all_pairs_feasible
        && post_release_evaluation.minimum_ad_m >= m_params.release_margin_m;
    applyFormationActivationGate(now_us, nominal_safe, sample, decision);
    const std::size_t activation_ownship_index = static_cast<std::size_t>(
        m_params.vehicle_id);
    const bool local_activation_trigger = sample.valid
        && sample.allow_new_activation && std::isfinite(sample.minimum_ad_m)
        && sample.minimum_ad_m < 0.0 && sample.unsafe_threat_mask != 0U;

    // Peer requests inform an active return assessment. Entry uses the
    // ownship pair evaluations and its formation gate.
    const auto component_mask = selectedComponentMemberMask(activation_ownship_index);
    const auto requests = selectedComponentActivationRequests(component_mask);
    const auto affected = sample.unsafe_threat_mask | requests;
    if (post_release_evaluation.valid) {
        decision.post_release_evaluated = true;
        decision.post_release_safe = nominal_safe;
        decision.post_release_minimum_ad_m =
            post_release_evaluation.minimum_ad_m;
        decision.post_release_evaluation_timestamp_us = now_us;
    }
    const ManeuverActivationStatus previous_status =
        m_activation_controller.status();
    CpaGuardCheck cpa{};
    decision.cpa_clear=false;
    decision.recovery_active = false;
    // A clock fault must never authorize a handoff or a fresh status report.
    decision.recovery_timestamp_us = m_evaluation_clock_fault ? 0 : now_us;
    if (m_stopped_stage_timing) {
        const auto steady = StoppedStageTiming::now();
        const auto wall = StoppedStageTiming::wallNow();
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            if (j == m_params.vehicle_id || !m_remote_decision_caches[j].valid) continue;
            const auto & peer = m_remote_decision_caches[j].decision;
            const auto * state = latestPeerAnchor(j);
            m_stopped_stage_timing->appendPeerClock({j, now_us, steady, wall,
                m_latest_belief_timestamp_us, m_latest_belief_received_steady_ns,
                peer.recovery_timestamp_us, peer.nominal_setpoint_timestamp_us,
                peer.callback_steady_ns, peer.callback_wall_ns, state ? state->source_timestamp_us : 0});
        }
    }
    if (m_params.cpa_guard_return_enabled) {
        sample.cpa_guard=true;
        // Publish only a live diagnostic. This policy never votes to release
        // a group, and it does not wait for a global all-nominal safe vote.
        decision.post_release_evaluated=post_release_evaluation.valid;
        decision.post_release_evaluation_timestamp_us=post_release_evaluation.valid ? now_us : 0;
        decision.post_release_safe=false;
        if (previous_status.active) {
            const bool new_request = requests != 0U;
            cpa=checkCpaReturn(now_us,previous_status,sample,nominal,new_request);
            decision.cpa_clear=cpa.cpa_clear;
            sample.allow_deactivation=cpa.permitted;
        }
        m_safe_rejoin_active=previous_status.active && !sample.allow_deactivation;
    } else if (m_params.dependency_return_enabled) {
        auto &r = output.dependency_report;
        r = nominal.evidence;
        r.stamp_us = now_us;
        r.active = previous_status.active;
        r.activation_us = previous_status.activation_timestamp_us;
        r.request_us = m_local_activation_request_timestamp_us;
        r.revision = r.active ? previous_status.latched_candidate_input_revision : 0;
        if (!sample.valid) r.faults |= DependencyReturn::InvalidExecution;
        if (!post_release_evaluation.valid) r.faults |= DependencyReturn::InvalidNominal;
        if (sample.valid && sample.minimum_ad_m < 0.0) r.faults |= DependencyReturn::Risk;
        if (r.active && !r.faults) {
            ManeuverActivationSample after;
            ManeuverSelectionDecision scratch;
            if (!buildActivationSample(now_us, after, scratch, nominal, true)
                || !std::isfinite(after.minimum_ad_m)
                || after.minimum_ad_m < m_params.release_margin_m)
                r.faults |= DependencyReturn::AfterRelease;
        }
        std::array<DependencyPeer,5> views{};
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            if (j==m_params.vehicle_id) continue;
            const auto &cache = m_remote_decision_caches[j];
            const auto &peer = cache.decision;
            const auto *active = nominal.active_peer_intents[j];
            views[j] = {cache.valid && peer.coordination_qualified
                    && (peer.activation_requested == (active != nullptr))
                    && peer.activation_requested == peer.command_execution_requested,
                peer.activation_requested, peer.activation_timestamp_us,
                peer.local_activation_request_timestamp_us,
                active ? active->candidate_input_revision : 0};
        }
        m_dependency_return.update(r, m_params.vehicle_id, m_params.total_agent_count,
            m_params.trajectory_refresh_period_us, m_params.release_dwell_us,
            m_nominal_published_us, views);
        // Keep the legacy all-aircraft vote negative: pair-specific permission
        // is not a vote to release an entire fleet running a different policy.
        decision.post_release_evaluated = sample.valid && post_release_evaluation.valid;
        decision.post_release_evaluation_timestamp_us = decision.post_release_evaluated ? now_us : 0;
        decision.post_release_safe = false;
        decision.post_release_peer_confirmed = r.released;
        sample.allow_deactivation = r.released;
        m_safe_rejoin_active = previous_status.active && !r.released;
    } else if (m_params.joint_return_enabled) {
        const bool active = previous_status.active;
        const bool risk = sample.valid && sample.minimum_ad_m < 0.0;
        bool ready = sample.valid && !risk && nominal_safe;
        if (active && ready) {
            ManeuverActivationSample after;
            ManeuverSelectionDecision scratch;
            ready = return_safety.safe_to_return && nominal.reverse_safe
                && buildActivationSample(now_us, after, scratch, nominal, true)
                && after.minimum_ad_m >= m_params.release_margin_m;
        }
        std::array<ReturnView, 5> views{};
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            const auto &cache = m_remote_decision_caches[j];
            const auto &peer = cache.decision;
            const auto stamp = peer.post_release_evaluation_timestamp_us;
            views[j] = {cache.valid && peer.coordination_qualified,
                peer.activation_requested,
                peer.post_release_evaluated && peer.post_release_safe
                    && stamp > previous_status.activation_timestamp_us && stamp <= now_us
                    && now_us-stamp <= m_params.maximum_belief_delay_us,
                peer.activation_timestamp_us, peer.local_activation_request_timestamp_us,
                !peer.post_release_evaluated || !peer.post_release_safe};
        }
        const auto result = m_return_barrier.update(now_us, m_params.vehicle_id,
            m_params.total_agent_count, m_params.trajectory_refresh_period_us,
            m_params.candidate_refresh_period_us, m_params.release_dwell_us,
            previous_status.activation_timestamp_us, m_local_activation_request_timestamp_us,
            previous_status.latched_candidate_input_revision, active, ready, risk, views);
        output.return_report = result.report;
        // Never reuse a retained positive result from a previous frame.
        decision.post_release_evaluated = sample.valid && post_release_evaluation.valid;
        decision.post_release_evaluation_timestamp_us =
            decision.post_release_evaluated ? now_us : 0;
        decision.post_release_safe = decision.post_release_evaluated && result.report.safe;
        decision.post_release_peer_confirmed = result.release;
        sample.allow_deactivation = result.release;
        m_safe_rejoin_active = active && !ready;
    } else if (previous_status.active) {
        sample.ownship_return = true;
        if (sample.valid) {
            m_dcpa.addThreats(now_us, affected, sample.activation_criteria_m);
        }
        // Stage 1 can clear even when nominal guidance is unavailable.
        // Continue to monitor it until the existing handoff actually occurs.
        decision.cpa_clear = !m_evaluation_clock_fault && requests == 0U && dcpaClear(now_us);
        std::uint32_t wanted{};
        bool return_clear = sample.valid && requests == 0U
            && checkOwnshipReturn(now_us, nominal, decision, wanted);
        if (m_params.paired_recovery_enabled) {
            paired.emplace();
            updatePairedRecovery(now_us,wanted,nominal,sample.valid && decision.cpa_clear
                && sample.minimum_ad_m >= 0.,return_clear,*paired,output);
            if (paired->usable) {
                nominal.paired_peer=paired->peer;
                nominal.paired_motion=&paired->motion;
                nominal.paired_fallback=&paired->fallback;
                // The responder still checks the requester's unilateral nominal fallback.
                if (!paired->responder && paired_recovery::sameInput(paired->own,nominal_input)) {
                    std::uint32_t unused{};
                    return_clear = checkOwnshipReturn(now_us,nominal,decision,unused);
                }
            }
            if (paired->responder || (paired->usable && !paired_recovery::sameInput(paired->own,nominal_input)))
                return_clear=false;
        }
        if (m_params.return_permission_enabled && !m_evaluation_clock_fault) {
            ReturnPermission::Episodes active{};
            for (int j = 0; j < m_params.total_agent_count; ++j) {
                const auto &cache = m_remote_decision_caches[j];
                if (sample.valid && decision.coordination_qualified && cache.valid
                    && cache.decision.coordination_qualified && cache.decision.activation_requested
                    && cache.decision.command_execution_requested && CpaGuardReturn::fresh(now_us,
                        cache.decision.recovery_timestamp_us, 2 * m_params.trajectory_refresh_period_us))
                    active[j] = cache.decision.activation_timestamp_us;
            }
            output.permission_report = m_return_permission.update(now_us, previous_status.activation_timestamp_us,
                m_params.vehicle_id, m_params.trajectory_refresh_period_us, wanted, active);
        }
        sample.allow_deactivation = decision.cpa_clear && return_clear
            && !(m_params.return_permission_enabled && m_return_permission.holding(now_us));
        if (m_params.slew_limited_return_enabled && decision.post_release_safe && decision.cpa_clear) {
            const auto period = m_params.trajectory_refresh_period_us;
            handoff_publication = m_execution_commands[m_params.vehicle_id].at(now_us, period);
            sample.handoff_input_reachable = handoff_publication && RecoveryGuidance::canReachNominal(
                handoff_publication->input.a_lat_cmd, nominal_input.a_lat_cmd, period,
                m_params.predictor_params, m_params.gravity_mps2);
        }
        m_safe_rejoin_active = !sample.allow_deactivation || !sample.handoff_input_reachable;
    } else {
        sample.allow_deactivation = false;
        m_safe_rejoin_active = false;
    }
    const ManeuverActivationStatus status =
        m_activation_controller.update(sample);
    if (m_params.cpa_guard_return_enabled) {
        if (status.just_activated)
            m_cpa_return.capture(status.activation_timestamp_us,sample.activation_criteria_m);
        if (previous_status.active && m_cpa_records) {
            cpa.released=status.just_deactivated;
            m_cpa_records->append(cpa);
        }
    }
    if (individual_return && status.just_activated) {
        m_dcpa = {};
        m_dcpa.addThreats(now_us, affected, sample.activation_criteria_m);
    }
    if (status.just_activated) {
        m_local_activation_request_timestamp_us = 0;
    }
    if (status.active && local_activation_trigger
        && m_local_activation_request_timestamp_us == 0) {
        // Publish the local activation once per episode.
        m_local_activation_request_timestamp_us = now_us;
    }
    if (m_params.dependency_return_enabled) {
        auto &r = output.dependency_report;
        r.activation_us = status.activation_timestamp_us;
        r.request_us = m_local_activation_request_timestamp_us;
        r.active = status.active;
        r.released = status.just_deactivated;
        if (status.active) {
            r.revision = status.latched_candidate_input_revision;
            r.nominal_published_us = 0;
        }
        if (status.just_activated || (local_activation_trigger && status.active)) {
            r.faults |= DependencyReturn::Risk;
            r.allow_peer_first = 0;
            r.ready = false;
        }
    }
    if (m_params.joint_return_enabled) {
        auto &report = output.return_report;
        report.activation_us = status.activation_timestamp_us;
        report.request_us = m_local_activation_request_timestamp_us;
        report.active = status.active;
        // The request token is held across heartbeats. Only a new token
        // or a live risk denotes a veto, not the mere existence of history.
        if (status.just_activated || (local_activation_trigger && status.active)) {
            report.safe = decision.post_release_safe = false;
            report.ready_us = report.target_us = 0;
            report.participants.fill(0);
            report.completed = false;
        }
    }
    if (m_selected_component_graph && (status.active || status.just_deactivated)) {
        for (std::size_t index = 0; index < m_remote_decision_caches.size(); ++index) {
            auto & peer = m_remote_decision_caches[index];
            if (!peer.valid) {
                continue;
            }
            // Consume only when actually participating, not merely when a
            // sample happened to be valid. An epoch change cannot drop intent.
            if ((!individual_return || sample.valid)
                && (component_mask & (std::uint32_t{1} << index)) != 0U) {
                peer.local_activation_request_consumed_through_us = std::max(
                    peer.local_activation_request_consumed_through_us,
                    peer.decision.local_activation_request_timestamp_us);
            }
            if (status.just_deactivated && m_params.joint_return_enabled) {
                // Release already requires fresh safe post-release reports
                // from all peers. Retire earlier starts in each sender's own
                // clock domain so late heartbeats cannot undo that release.
                peer.local_activation_request_consumed_through_us = std::max(
                    peer.local_activation_request_consumed_through_us,
                    peer.decision.post_release_evaluation_timestamp_us);
            }
        }
    }
    decision.activation_requested = status.active;
    decision.activation_just_started = status.just_activated;
    decision.activation_just_ended = status.just_deactivated;
    decision.activation_timestamp_us = status.activation_timestamp_us;
    decision.local_activation_request_timestamp_us =
        m_local_activation_request_timestamp_us;
    decision.deactivation_reason = status.deactivation_reason;
    if (!status.active) {
        m_recovery = {};
        m_recovery_reentry = {};
        m_safe_rejoin_active = false;
    }
    decision.safe_rejoin_active = m_safe_rejoin_active;
    if (status.active) {
        decision.ownship_candidate_id = status.latched_candidate_id;
        decision.ownship_candidate_valid = true;
        decision.ownship_input = status.latched_input;
        // Keep the discrete emergency command and coordination identity
        // latched during recovery. Revert to it on any failed safety check.
        estimation::PredictInput recovered{};
        const bool continuing = m_recovery.stamp_us != 0;
        const bool hold_only = !decision.post_release_evaluated;
        auto & trace = output.recovery_trace;
        const auto check = [&]() {
            if (m_params.recovery_mode == RecoveryMode::Disabled || status.just_activated)
                return false;
            if (m_evaluation_clock_fault) { trace.reason = "evaluation_clock"; return false; }
            if (!decision.cpa_clear) { trace.reason = "cpa_blocked"; return false; }
            if (!sample.valid) {
                trace.reason = nominal.peer_error ? nominal.peer_error : "monitor_unavailable";
                trace.peer = nominal.failed_peer;
                return false;
            }
            if (continuing && !(sample.minimum_ad_m >= 0.)) {
                trace.reason = "current_ad";
                return false;
            }
            // Incomplete return evidence never starts Recovery or advances
            // the handoff dwell. A continuing step may only recheck its
            // exact previous input, using the current frame and all peers.
            if (hold_only && (!continuing || !usesNominalTarget(m_params.recovery_mode))) {
                trace.reason = "return_unavailable";
                return false;
            }
            if (m_params.slew_limited_return_enabled && decision.post_release_safe && !handoff_publication) {
                trace.reason = "handoff_missing_published_input";
                return false;
            }
            if (!(paired && (paired->usable || paired->responder)) && !continuing && decision.post_release_safe && sample.handoff_input_reachable
                && !(m_params.return_permission_enabled && m_return_permission.holding(now_us))) return false;
            if (paired && paired->responder && now_us >= m_pair_grant.start && !paired->usable) {
                trace.reason="paired_slot_fallback";
                return false;
            }
            if (paired && paired->usable) {
                if (hold_only) return false;
                trace.reason="paired_step";
                return recoveryCommand(now_us,nominal,status.latched_input,recovered,false,trace,nullptr,
                    &paired->own,paired->responder);
            }
            return recoveryCommand(now_us, nominal, status.latched_input, recovered,
                                   hold_only, trace, handoff_publication ? &handoff_publication->input : nullptr);
        };
        const bool certified = check();
        // Capture the worker's actual inputs. Recorder arrival order cannot
        // tell which snapshot was available when this check ran.
        if (trace.peer >= 0 && trace.peer < m_params.total_agent_count) {
            const auto & cache = m_remote_decision_caches[trace.peer];
            if (cache.valid) trace.peer_report_us = cache.decision.recovery_timestamp_us;
            const auto * anchor = latestPeerAnchor(trace.peer);
            if (anchor) trace.peer_state_us = anchor->source_timestamp_us;
        }
        if (!certified) {
            if (continuing) {
                trace.event = "fallback";
                if (!trace.reason) trace.reason = "input_limits";
            }
            m_recovery_reentry.reject(continuing);
        }
        if (certified) {
            // A gap hold is available only in continuous Recovery.
            // Re-entry still requires new, current reports from every peer.
            auto oldest_report = now_us;
            for (int j = 0; j < m_params.total_agent_count; ++j) {
                if (j == m_params.vehicle_id) continue;
                oldest_report = std::min(oldest_report,
                    m_remote_decision_caches[j].decision.recovery_timestamp_us);
            }
            decision.recovery_active = m_recovery_reentry.allow(
                now_us, m_params.trajectory_refresh_period_us, oldest_report);
        }
        if (decision.recovery_active) {
            decision.ownship_input = recovered;
            if (hold_only) {
                trace.event = "hold";
                if (!trace.reason) trace.reason = "return_unavailable";
            } else if (trace.reason) {
                const bool held = continuing && recovered.a_lat_cmd == m_recovery.input.a_lat_cmd;
                trace.event = held ? "hold" : "partial_step";
            }
            const auto evaluated_us = hold_only ? m_recovery.evaluated_us : now_us;
            m_recovery = {now_us, m_latest_state.phi, recovered, evaluated_us};
        } else {
            m_recovery = {};
        }
        m_current_best_id = status.latched_candidate_id;
    } else {
        decision.ownship_candidate_valid = candidateIsValid(
            m_selected_candidate_valid_mask,
            static_cast<std::size_t>(m_params.vehicle_id));
    }

    output.paired_applied = paired && paired->usable && (status.just_deactivated || decision.recovery_active);
    m_latest_selection_decision = decision;
    if (force_decision_output || output.paired_report.stamp || status.just_activated
        || status.just_deactivated) {
        output.decision = decision;
        output.has_decision = true;
    }
}


}  // namespace collision_avoidance::selection
