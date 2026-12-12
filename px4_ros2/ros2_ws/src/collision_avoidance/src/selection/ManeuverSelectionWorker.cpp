#include <collision_avoidance/selection/ManeuverSelectionWorker.hpp>
#include "ManeuverSelectionWorkerInternal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <thread>
#include <utility>

namespace collision_avoidance::selection
{
using namespace worker_detail;

namespace
{
std::uint64_t steadyNowNs() noexcept
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

ManeuverSelectionWorker::ManeuverSelectionWorker(
    const ManeuverSelectionWorkerParams & params)
: m_params(params),
  m_predictor(params.predictor_params),
  m_candidate_table(estimation::makeLevelTurnCandidateTable(
      params.ground_speed_command_mps,
      std::numeric_limits<double>::quiet_NaN(),
      params.gravity_mps2)),
  m_sender(m_predictor, m_candidate_table),
  m_receiver(m_predictor, params.uncertainty_params),
  m_uncertainty(params.uncertainty_params),
  m_pair_evaluator(params.evaluator_params),
  m_barrier_evaluator(params.evaluator_params),
  m_joint_evaluator(params.evaluator_params),
  m_activation_controller((params.joint_return_enabled || params.dependency_return_enabled) ? 0 : params.release_dwell_us,
      2 * params.trajectory_refresh_period_us),
  m_v4_safe_control(params.v4_safe_control_params),
  m_mode_b_interpolator(params.mode_b_interpolator_params),
  m_mode_b_intent_adapter(params.mode_b_intent_adapter_params),
  m_v4_candidate_adapter(params.v4_candidate_adapter_params),
  m_evaluation_worker(params.evaluator_params, params.interaction_graph_params,
      params.predictor_params, params.uncertainty_params),
  m_remote_trajectory_worker(params.vehicle_id, params.total_agent_count,
      params.exhaustive_test_mode ? kExhaustiveCandidatesPerAircraft : kCandidatesPerAircraft,
      params.predictor_params, params.uncertainty_params, params.stopped_stage_timing_enabled),
  m_input_storage(std::make_unique<InputStorage>())
{
    if (m_params.interaction_graph_params.enabled) {
        if (m_params.evaluation_clock && !v4CutoverMode() && m_params.exhaustive_test_mode
            && m_params.trajectory_refresh_period_us > 0) {
            // One epoch plus its two boundaries. Bound heap use for longer configured epochs.
            const auto frames = m_params.candidate_refresh_period_us / m_params.trajectory_refresh_period_us;
            if (params.plan_ahead_enabled && params.execution_policy == ManeuverExecutionPolicy::AmacAdThreshold
                && params.coordination_delay_us == params.candidate_refresh_period_us
                && params.trajectory_refresh_period_us < params.coordination_delay_us) {
                m_upcoming_plan = std::make_unique<UpcomingPlan>();
            }
            m_common_candidate_frames.resize(std::min<std::uint64_t>(frames, 30) + 2);
        } else {
            m_epoch_certification_candidate_sets = std::make_unique<MultiAircraftExhaustiveCandidateIntentSets>();
        }
    }
    if (m_params.stopped_stage_timing_enabled) {
        m_stopped_stage_timing = std::make_unique<StoppedStageTiming>();
        if (m_params.cpa_guard_return_enabled) m_cpa_records = std::make_unique<CpaRecords>();
    }
    if (m_params.masd_diagnostics_enabled) {
        m_budget_records = std::make_unique<StoppedBudgetRecords>();
        if (m_params.interaction_graph_params.enabled)
            m_graph_records = std::make_unique<StoppedGraphRecords>();
    }
    if (m_params.formation_discrimination_enabled) {
        m_formation_discriminator.emplace(
            m_params.formation_boundary_config);
    }
    m_selected_candidate_ids.fill(0U);
    m_latest_selection_decision.selected_candidate_ids.fill(0U);
    m_latest_selection_decision.proposed_candidate_ids.fill(0U);
}

ManeuverSelectionWorker::~ManeuverSelectionWorker()
{
    stop();
}

bool ManeuverSelectionWorker::start(std::function<void()> on_coordination_ready)
{
    if (!validParams(m_params)) {
        return false;
    }
    bool expected = false;
    if (!m_running.compare_exchange_strong(expected, true)) {
        return false;
    }
    try {
        m_on_coordination_ready = std::move(on_coordination_ready);
        m_evaluation_worker.start();
        m_remote_trajectory_worker.start();
        m_thread = std::thread(&ManeuverSelectionWorker::workerLoop, this);
    } catch (...) {
        m_running.store(false, std::memory_order_release);
        m_evaluation_worker.stop();
        m_remote_trajectory_worker.stop();
        throw;
    }
    return true;
}

void ManeuverSelectionWorker::stop()
{
    m_running.store(false, std::memory_order_release);
    if (m_thread.joinable()) {
        m_thread.join();
    }
    m_evaluation_worker.stop();
    m_remote_trajectory_worker.stop();
    if (m_upcoming_plan) *m_upcoming_plan = {};
}

bool ManeuverSelectionWorker::running() const noexcept
{
    return m_running.load(std::memory_order_acquire);
}

void ManeuverSelectionWorker::stopAndWriteStageTiming(std::ostream & out)
{
    stop();
    if (m_stopped_stage_timing) {
        m_stopped_stage_timing->write(out, m_params.vehicle_id, 2);
        out << "[stop-selection-worker]," << m_params.vehicle_id << ','
            << m_selection_submitted.load() << ',' << m_selection_completed.load() << ','
            << m_selection_busy.load() << ',' << m_selection_expired.load() << '\n';
        m_remote_trajectory_worker.writeStoppedStatistics(out);
        for (int j = 0; j < m_params.total_agent_count; ++j) {
            if (j == m_params.vehicle_id) continue;
            const auto & peer = m_input_storage->peers[j];
            out << "[stop-peer-alignment]," << m_params.vehicle_id << ',' << j << ','
                << peer.shared << ',' << peer.independent << ',' << peer.hits << '\n';
        }
        if (m_cpa_records) {
            out << "[stop-cpa-count]," << m_cpa_records->size << ',' << m_cpa_records->dropped << '\n';
            for (std::size_t i=0; i<m_cpa_records->size; ++i) {
                const auto &r=m_cpa_records->records[i];
                out << "[stop-cpa]," << r.stamp << ',' << r.episode << ',' << r.revision
                    << ',' << r.cpa_margin << ',' << r.transition_ad << ',' << r.selected_ad
                    << ',' << r.fresh << ',' << r.current_safe << ',' << r.cpa_clear
                    << ',' << r.transition_safe << ',' << r.permitted << ',' << r.released << ',' << unsigned(r.input) << '\n';
            }
        }
    }
}

bool ManeuverSelectionWorker::enqueueInput(const WorkerInput & input) noexcept
{
    std::size_t partition = 0;
    if (input.kind == InputKind::RemoteDecision || input.kind == InputKind::ReturnVote
        || input.kind == InputKind::DependencyVote || input.kind == InputKind::PairedRecovery) {
        const int peer = input.remote_vehicle_id;
        if (peer < 0 || peer >= m_params.total_agent_count || peer == m_params.vehicle_id) {
            return false;
        }
        partition = static_cast<std::size_t>(peer < m_params.vehicle_id ? peer + 1 : peer);
    }
    return m_input_storage->inbox.try_push(partition, input);
}

bool ManeuverSelectionWorker::pushOwnshipBelief(
    const ManeuverSelectionBeliefSnapshot & snapshot,
    const BeliefArrivalTiming & arrival) noexcept
{
    WorkerInput input;
    input.kind = InputKind::OwnshipBelief;
    input.belief = snapshot;
    // This arrival anchor drives scheduling, independently of diagnostics.
    // Retain the common-state clock; do not substitute the Pi's wall clock.
    input.belief_enqueue_ns = steadyNowNs();
    if (m_stopped_stage_timing) {
        input.arrival = arrival;
    }
    if (!enqueueInput(input)) {
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        m_dropped_ownship_beliefs.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool ManeuverSelectionWorker::pushPeerState(const formation::AlignedPeerState & sample) noexcept
{
    if (sample.vehicle_id < 0 || sample.vehicle_id >= m_params.total_agent_count
        || sample.vehicle_id == m_params.vehicle_id) return false;
    if (m_input_storage->peer_states.try_push(sample)) return true;
    ++m_dropped_inputs;
    return false;
}

bool ManeuverSelectionWorker::pushDcpaOdometry(const DcpaOdometrySample & sample) noexcept
{
    if (!m_params.dcpa_use_odometry || sample.vehicle_id < 0
        || sample.vehicle_id >= m_params.total_agent_count) return false;
    if (m_input_storage->odometry.try_push(sample)) return true;
    m_input_storage->odometry_lost.store(true, std::memory_order_release);
    m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
    return false;
}

bool ManeuverSelectionWorker::pushAirspeed(
    const ManeuverSelectionAirspeedSnapshot & snapshot) noexcept
{
    WorkerInput input;
    input.kind = InputKind::Airspeed;
    input.airspeed = snapshot;
    if (!enqueueInput(input)) {
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool ManeuverSelectionWorker::pushNominalSetpoint(
    const ManeuverSelectionNominalSetpointSnapshot & snapshot) noexcept
{
    WorkerInput input;
    input.kind = InputKind::NominalSetpoint;
    input.nominal = snapshot;
    if (!enqueueInput(input)) {
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool ManeuverSelectionWorker::pushRemoteIntent(
    int remote_vehicle_id,
    const estimation::TrajectoryIntentPacket & packet) noexcept
{
    if (!m_remote_trajectory_worker.push(remote_vehicle_id, packet)) {
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        m_dropped_remote_intents.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool ManeuverSelectionWorker::pushPublishedSetpoint(
    const ManeuverSelectionPublishedSetpointSnapshot & snapshot) noexcept
{
    WorkerInput input;
    input.kind = InputKind::PublishedSetpoint;
    input.published = snapshot;
    if (!enqueueInput(input)) {
        m_published_input_history_lost.store(true, std::memory_order_release);
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

bool ManeuverSelectionWorker::pushPairedRecovery(int id, const paired_recovery::Report &report) noexcept
{
    if (!m_params.paired_recovery_enabled || id < 0 || id == m_params.vehicle_id
        || id >= m_params.total_agent_count || report.peer != m_params.vehicle_id
        || !paired_recovery::valid(report, m_params.trajectory_refresh_period_us)) return false;
    WorkerInput input;
    input.kind = InputKind::PairedRecovery;
    input.remote_vehicle_id = id;
    input.paired = report;
    if (enqueueInput(input)) return true;
    m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
    return false;
}

bool ManeuverSelectionWorker::pushReturnPermission(int id, const ReturnPermissionReport & report) noexcept
{
    if (!m_params.return_permission_enabled || id < 0 || id == m_params.vehicle_id
        || id >= m_params.total_agent_count) return false;
    WorkerInput input;
    input.kind = InputKind::ReturnPermission;
    input.remote_vehicle_id = id;
    input.permission = report;
    if (enqueueInput(input)) return true;
    m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
    return false;
}

bool ManeuverSelectionWorker::pushDependencyReport(int id, const DependencyReport & report) noexcept
{
    if (!m_params.dependency_return_enabled) return false;
    WorkerInput input;
    input.kind = InputKind::DependencyVote;
    input.remote_vehicle_id = id;
    input.dependency = report;
    if (enqueueInput(input)) return true;
    m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
    return false;
}

bool ManeuverSelectionWorker::pushReturnReport(int id, const ReturnReport & report) noexcept
{
    if (!m_params.joint_return_enabled) return false;
    WorkerInput input;
    input.kind = InputKind::ReturnVote;
    input.remote_vehicle_id = id;
    input.vote = report;
    if (enqueueInput(input)) return true;
    m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
    return false;
}

bool ManeuverSelectionWorker::pushRemoteDecision(
    int remote_vehicle_id,
    const ManeuverSelectionPeerDecision & decision) noexcept
{
    WorkerInput input;
    input.kind = InputKind::RemoteDecision;
    input.remote_vehicle_id = remote_vehicle_id;
    input.decision = decision;
    if (!enqueueInput(input)) {
        m_dropped_inputs.fetch_add(1, std::memory_order_relaxed);
        m_dropped_remote_decisions.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

void ManeuverSelectionWorker::setActivationEnabled(bool enabled) noexcept
{
    m_activation_enabled.store(enabled, std::memory_order_release);
}

std::optional<ManeuverSelectionWorkerOutput>
ManeuverSelectionWorker::tryPopOutput() noexcept
{
    return m_output_queue.try_pop();
}

bool ManeuverSelectionWorker::processPendingForTest(
    std::uint64_t belief_elapsed_us, bool run_selection, bool run_remote)
{
    if (running() || !validParams(m_params)) {
        return false;
    }
    const bool remote_processed = run_remote
        && m_remote_trajectory_worker.processAvailableForTest();
    return processPending(belief_elapsed_us, run_selection) || remote_processed;
}

std::uint64_t ManeuverSelectionWorker::droppedInputCount() const noexcept
{
    return m_dropped_inputs.load(std::memory_order_relaxed);
}

std::uint64_t ManeuverSelectionWorker::droppedOutputCount() const noexcept
{
    return m_dropped_outputs.load(std::memory_order_relaxed);
}

std::size_t ManeuverSelectionWorker::activeCandidateCount() const noexcept
{
    return m_params.exhaustive_test_mode
        ? kExhaustiveCandidatesPerAircraft
        : kCandidatesPerAircraft;
}

bool ManeuverSelectionWorker::v4CutoverMode() const noexcept
{
    return m_params.v4_safe_control_enabled && !m_params.v4_shadow_only;
}

bool ManeuverSelectionWorker::allV4CutoverParticipantsReady(
    const ManeuverSelectionDecision & local_decision) const noexcept
{
    if (!v4CutoverMode() || !v4CutoverCandidateReady(local_decision)) {
        return false;
    }
    for (int aircraft = 0;
         aircraft < m_params.total_agent_count; ++aircraft) {
        if (aircraft == m_params.vehicle_id) {
            continue;
        }
        const RemoteDecisionCache & peer = m_remote_decision_caches[
            static_cast<std::size_t>(aircraft)];
        if (!peer.valid
            || !peer.decision.coordination_qualified
            || !peer.decision.v4_cutover_candidate_ready
            || peer.decision.v4_control_architecture
                != m_params.v4_control_architecture) {
            return false;
        }
    }
    return true;
}

void ManeuverSelectionWorker::workerLoop()
{
    using namespace std::chrono_literals;
    while (m_running.load(std::memory_order_acquire)) {
        processPending();
        std::this_thread::sleep_for(1ms);
    }
    processPending();
}

bool ManeuverSelectionWorker::processPending(
    std::optional<std::uint64_t> belief_elapsed_us, bool run_selection_inline)
{
    const bool measure = static_cast<bool>(m_stopped_stage_timing);
    PipelineTimingRecord pipeline{};
    if (measure) pipeline.start_ns = StoppedStageTiming::now();
    bool consumed_input = false;
    if (run_selection_inline) m_evaluation_worker.processOneForTest();
    auto & peer_states = m_input_storage->peer_states;
    const auto pending_states = peer_states.sizeForConsumer();
    for (std::size_t i = 0; i < pending_states; ++i) {
        const auto state = *peer_states.try_pop();
        m_input_storage->peers[state.vehicle_id].observe(state);
    }
    if (m_params.dcpa_use_odometry) {
        auto & storage = *m_input_storage;
        const auto count = storage.odometry.sizeForConsumer();
        for (std::size_t i = 0; i < count; ++i) {
            storage.dcpa_tracks.observe(*storage.odometry.try_pop());
        }
        if (storage.odometry_lost.exchange(false, std::memory_order_acq_rel)) {
            storage.dcpa_tracks = {};
        }
    }
    const auto clock = m_params.evaluation_clock ? m_params.evaluation_clock() : EvaluationTime{};
    const auto frame = controlFrame(clock.reference_us);
    bool accepted_belief = false;
    bool received_frame_target = false;
    const auto input_count = m_input_storage->inbox.drainTo(m_input_storage->batch);
    for (std::size_t index = 0; index < input_count; ++index) {
        const auto * input = &m_input_storage->batch[index];
        consumed_input = true;
        if (measure) ++pipeline.input_count;
        if (input->kind == InputKind::OwnshipBelief) {
            const auto begin = measure ? StoppedStageTiming::now() : 0;
            if (m_params.evaluation_clock) {
                auto & history = m_input_storage->beliefs;
                history[m_input_storage->belief_head] = {input->belief, input->arrival, input->belief_enqueue_ns};
                m_input_storage->belief_head = (m_input_storage->belief_head + 1) % history.size();
                if (measure) ++pipeline.belief_count;
                continue;
            }
            const bool newer_belief = !m_has_latest_belief
                || input->belief.timestamp_us > m_latest_belief_timestamp_us;
            const bool accepted = acceptOwnshipBelief(input->belief);
            if (accepted && newer_belief) {
                accepted_belief = true;
                m_latest_belief_received_steady_ns = input->belief_enqueue_ns;
            }
            if (measure) {
                const auto end = StoppedStageTiming::now();
                ++pipeline.belief_count;
                pipeline.belief_processing_ns += end - begin;
                m_stopped_stage_timing->appendBelief({input->belief.timestamp_us,
                    input->belief.timestamp_sample_us, input->arrival,
                    input->belief_enqueue_ns, begin, end, accepted});
            }
        } else if (input->kind == InputKind::Airspeed) {
            acceptAirspeed(input->airspeed);
        } else if (input->kind == InputKind::NominalSetpoint) {
            const bool first = !m_has_latest_nominal || m_latest_nominal.timestamp_us != frame;
            if (acceptNominalSetpoint(input->nominal) && first && frame
                && input->nominal.timestamp_us == frame) received_frame_target = true;
        } else if (input->kind == InputKind::PublishedSetpoint) {
            acceptPublishedSetpoint(input->published);
        } else if (input->kind == InputKind::PairedRecovery) {
            auto &stored = m_pair_received[input->remote_vehicle_id];
            if (input->paired.stamp > frame || input->paired.start < frame) continue;
            if (input->paired.stamp > stored.stamp ||
                (input->paired.stamp == stored.stamp && input->paired.grant() && !stored.grant())) stored = input->paired;
        } else if (input->kind == InputKind::ReturnPermission) {
            m_return_permission.receive(input->remote_vehicle_id, input->permission);
        } else if (input->kind == InputKind::DependencyVote) {
            m_dependency_return.receive(input->remote_vehicle_id, input->dependency);
        } else if (input->kind == InputKind::ReturnVote) {
            m_return_barrier.receive(input->remote_vehicle_id, input->vote);
        } else {
            acceptRemoteDecision(input->remote_vehicle_id, input->decision);
        }
    }

    // Only completed immutable batches cross from the reconstruction thread.
    // Capture a finite batch; arrivals cannot extend this owner pass. Ownship
    // inputs and peer activation/decision events above never wait for decoding.
    const auto remote_count = m_remote_trajectory_worker.readyCount();
    for (std::size_t index = 0; index < remote_count; ++index) {
        const auto * completed = m_remote_trajectory_worker.readyResult();
        const auto begin = measure ? StoppedStageTiming::now() : 0;
        const auto candidate_count = completed->count;
        acceptRemoteCandidateSet(*completed);
        m_remote_trajectory_worker.releaseResult();
        consumed_input = true;
        if (measure) {
            // Owner installation only now; reconstruction has separate stopped
            // counters and is not attributed to this owner's input processing.
            pipeline.remote_processing_ns += StoppedStageTiming::now() - begin;
            pipeline.remote_count += candidate_count;
        }
    }

    if (m_params.evaluation_clock && frame && frame >= m_last_processing_timestamp_us) {
        auto & history = m_input_storage->beliefs;
        // Scan newest arrival first. An out-of-order or ineligible measurement
        // cannot displace a newer already accepted Belief.
        for (std::size_t i = 1; i <= history.size(); ++i) {
            const auto & entry = history[(m_input_storage->belief_head + history.size() - i) % history.size()];
            const auto stamp = entry.belief.timestamp_us;
            if (!stamp || stamp <= m_latest_belief_timestamp_us || stamp > frame) continue;
            const auto begin = measure ? StoppedStageTiming::now() : 0;
            const bool accepted = acceptOwnshipBelief(entry.belief);
            if (measure) {
                const auto end = StoppedStageTiming::now();
                pipeline.belief_processing_ns += end - begin;
                m_stopped_stage_timing->appendBelief({stamp, entry.belief.timestamp_sample_us,
                    entry.arrival, entry.enqueue_ns, begin, end, accepted});
            }
            if (!accepted) continue;
            m_latest_belief_received_steady_ns = entry.enqueue_ns;
            accepted_belief = true;
            break;
        }
    }
    if (measure) pipeline.drain_end_ns = StoppedStageTiming::now();

    if (m_published_input_history_lost.exchange(false, std::memory_order_acq_rel)) {
        // A dropped command could be a switch; never propagate through that
        // unknown interval using the previous command as if it were confirmed.
        m_nominal_published_us = 0;
        m_published_input_head = 0;
        m_published_input_count = 0;
        m_execution_commands[m_params.vehicle_id] = {};
        m_input_storage->beliefs = {};
        m_latest_belief_timestamp_us = 0;
        m_has_latest_belief = false;
        m_has_latest_state = false;
    }
    const auto finish_without_frame = [&]() {
        if (measure && consumed_input) {
            pipeline.source_us = m_latest_state_timestamp_us;
            pipeline.end_ns = StoppedStageTiming::now();
            m_stopped_stage_timing->appendPipeline(pipeline);
        }
        return consumed_input;
    };
    const auto reject_frame = [&]() {
        m_has_latest_state = false;
        if (!m_params.evaluation_clock || m_evaluation_clock_fault) return finish_without_frame();
        m_evaluation_clock_fault = true;
        if (m_upcoming_plan) *m_upcoming_plan = {};
        if (m_stopped_stage_timing)
            m_stopped_stage_timing->appendClock({frame, clock.reference_us, 0, 0,
                clock.wall_us, clock.uncertainty_us, true, false});
        if (!m_has_selected_combination) return finish_without_frame();
        ManeuverSelectionWorkerOutput fault;
        fault.generated_timestamp_us = m_last_processing_timestamp_us;
        fault.selection_epoch = m_selection_epoch;
        updateActivationState(m_last_processing_timestamp_us, true, fault);
        if (!fault.has_decision) return finish_without_frame();
        fault.decision.command_execution_requested = m_activation_enabled.load(std::memory_order_acquire)
            && maneuverCommandExecutionRequested(m_params.execution_policy, fault.decision);
        m_latest_selection_decision.command_execution_requested = fault.decision.command_execution_requested;
        const bool sent = publishOutput(fault);
        if (!sent) m_evaluation_clock_fault = false;  // retry the invalidation on the next pass
        return sent;
    };
    if (m_params.evaluation_clock && (!frame || frame < m_last_processing_timestamp_us))
        return reject_frame();
    if (!m_has_latest_belief) {
        return reject_frame();
    }
    // In SITL, consume incoming packets immediately but evaluate at most
    // once per local sensor instant. A result arriving between sensor ticks
    // is handled on the next observation, without replaying a stale frame.
    if (!m_params.evaluation_clock && m_params.sitl_lockstep && m_latest_belief_timestamp_us <= m_last_processing_timestamp_us) {
        return finish_without_frame();
    }

    // Fresh input keeps its source time. Between inputs, let due frames run
    // using elapsed monotonic time, as the existing command-history publisher
    // does. This is not a network-age estimate or a new clock conversion.
    const std::uint64_t elapsed_us = belief_elapsed_us.value_or(
        accepted_belief ? 0 :
        (steadyNowNs() - m_latest_belief_received_steady_ns) / 1000);
    if (elapsed_us > m_params.maximum_belief_delay_us
        || elapsed_us > std::numeric_limits<std::uint64_t>::max()
            - m_latest_belief_timestamp_us) {
        return reject_frame();
    }
    // In lockstep, advancing by host elapsed time creates different clocks
    // on the five workers when Gazebo pauses or runs below real time.
    // Retain the wall-time outage check above. Only a local observation
    // advances the scheduling clock, including during asynchronous commits.
    const std::uint64_t due_time_us = m_params.evaluation_clock ? frame : std::max(m_last_processing_timestamp_us,
        m_latest_belief_timestamp_us + (m_params.sitl_lockstep ? 0 : elapsed_us));
    if (due_time_us - m_latest_belief_sample_timestamp_us
        > m_params.maximum_belief_delay_us) {
        return reject_frame();
    }
    if (m_upcoming_plan) prepareUpcomingPlan(due_time_us, run_selection_inline);
    // Both local producers use the same frame. Give the local guidance calculation
    // the first half of the existing period; a missing target never gates a peer
    // or prevents the independent emergency assessment at the cutoff.
    if (m_params.evaluation_clock && frame > m_last_processing_timestamp_us
        && m_activation_enabled.load(std::memory_order_acquire)
        && (!m_has_latest_nominal || m_latest_nominal.timestamp_us != frame)
        && clock.reference_us - frame < control_period_us / 2)
        return finish_without_frame();
    const bool retry_nominal = received_frame_target && frame == m_last_processing_timestamp_us;
    // A new belief inside an unresolved release window lets the owner
    // re-evaluate both safety and consent before the next periodic refresh.
    // Do not poll between beliefs or advance the trajectory scheduler.
    const bool recheck_return = m_params.joint_return_enabled && accepted_belief
        && m_return_barrier.needsRecheck(due_time_us, m_params.trajectory_refresh_period_us);
    const bool frame_due = recheck_return || !m_candidate_set_initialized
        || due_time_us >= m_next_candidate_refresh_timestamp_us
        || due_time_us >= m_next_trajectory_refresh_timestamp_us
        || (!m_epoch_evaluated && due_time_us >= m_epoch_generation_timestamp_us
            && due_time_us - m_epoch_generation_timestamp_us >= m_params.coordination_delay_us);
    const bool pending_event = retry_nominal || (consumed_input && m_pending_proposal.valid
        && !m_pending_proposal.resolved) || (!m_upcoming_plan && m_evaluation_worker.readyResult());
    if (m_params.evaluation_clock && (frame_due || pending_event || m_evaluation_clock_fault)) {
        if (!prepareStateAt(due_time_us)) return reject_frame();
        m_evaluation_clock_fault = false;
    }
    const bool frame_ready = frame_due && (m_params.evaluation_clock || prepareStateAt(due_time_us));
    // Peer agreement is an input event, not a new prediction frame. It may use
    // the existing valid state/trajectory at their unchanged source times;
    // do not make it wait for history needed only to advance the next frame.
    if (!frame_ready && !(pending_event && m_has_latest_state
            && m_latest_state_timestamp_us >= m_last_processing_timestamp_us)) {
        return finish_without_frame();
    }
    const std::uint64_t now_us = m_latest_state_timestamp_us;
    m_last_processing_timestamp_us = now_us;
    if (!m_candidate_set_initialized) {
        initializeCandidateSet(now_us);
    }

    ManeuverSelectionWorkerOutput output;
    output.generated_timestamp_us = now_us;
    output.selection_epoch = m_selection_epoch;
    bool selection_completed = !m_upcoming_plan && consumeSelectionEvaluation(due_time_us, output);

    // Timestamps only here; persist records after the existing output handoff.
    std::array<StageTimingRecord, 3> timing{};
    std::size_t timing_count = 0;

    const bool selection_due = frame_ready && !m_epoch_evaluated
        && now_us >= m_epoch_generation_timestamp_us
        && now_us - m_epoch_generation_timestamp_us
            >= m_params.coordination_delay_us;
    if (selection_due) {
        const std::uint64_t common_evaluation_timestamp_us =
            m_epoch_generation_timestamp_us
            + m_params.coordination_delay_us;
        // All participants certify the frozen library at the same epoch boundary.
        // An overdue job cannot mix this frame's state with a past evaluation time.
        if (!m_params.evaluation_clock || common_evaluation_timestamp_us == now_us) {
            if (m_upcoming_plan) {
                PlanSources sources{};
                if (m_upcoming_plan->ready_before_boundary
                    && m_upcoming_plan->submitted_target == now_us
                    && collectPlanInputs(now_us, now_us, sources) && sources == m_upcoming_plan->submitted) {
                    selection_completed = consumeSelectionEvaluation(now_us, output);
                }
                m_upcoming_plan->ready_before_boundary = false;
            } else {
                submitSelectionEvaluation(common_evaluation_timestamp_us, output);
            }
            if (!m_upcoming_plan && run_selection_inline) {
                m_evaluation_worker.processOneForTest();
                selection_completed |= consumeSelectionEvaluation(due_time_us, output);
            }
        }
        if (m_upcoming_plan && !selection_completed && m_pending_proposal.valid) {
            // A late peer confirmation belongs to the expired proposal. Keep the
            // last committed tuple, including its activation state.
            m_pending_proposal = {};
            m_latest_selection_decision.proposal_valid = false;
            m_latest_selection_decision.proposal_consensus_confirmed = false;
            output.decision = m_latest_selection_decision;
            output.has_decision = true;
        }
        m_epoch_evaluated = true;
    }

    if (frame_ready && now_us >= m_next_candidate_refresh_timestamp_us) {
        refreshCandidateSet(now_us);
        output.selection_epoch = m_selection_epoch;
    }

    bool trajectory_refreshed = false;
    if (frame_ready && now_us >= m_next_trajectory_refresh_timestamp_us) {
        const auto begin = measure ? StoppedStageTiming::now() : 0;
        if (!v4CutoverMode() || !m_v4_cutover_ready) {
            buildCurrentIntentSet(now_us, output);
        }
        if (m_params.v4_safe_control_enabled) {
            evaluateV4(now_us, output);
        }
        if (v4CutoverMode()) {
            const bool v4_candidates_valid = output.has_decision
                && v4CutoverCandidateReady(output.decision);
            if (v4_candidates_valid
                && (!m_v4_epoch_candidates_valid
                    || m_v4_epoch_candidate_selection_epoch
                        != m_selection_epoch)) {
                // Candidate commands are a 4 Hz selection-epoch snapshot.
                // Their trajectories are still regenerated from the latest
                // belief at 20 Hz below, but the command revisions must stay
                // fixed long enough for distributed proposal consensus.
                m_v4_epoch_candidates = output.decision.v4_candidates;
                m_v4_epoch_candidate_selection_epoch = m_selection_epoch;
                m_v4_epoch_candidates_valid = true;
            }
            if (!m_v4_cutover_ready
                && v4_candidates_valid
                && allV4CutoverParticipantsReady(output.decision)) {
                // Phase 1 keeps publishing the selected legacy bootstrap
                // intent. Only after every participant has independently
                // advertised a usable V4 set do we enter phase 2 and publish
                // V4 intents for the existing proposal/consensus path.
                m_v4_cutover_ready = true;
            }
            const bool active = m_activation_controller.status().active;
            const bool retain_selected_v4 =
                m_has_selected_combination && m_selected_v4_cutover;
            const bool epoch_candidates_available =
                m_v4_epoch_candidates_valid
                && m_v4_epoch_candidate_selection_epoch
                    == m_selection_epoch;
            if (m_v4_cutover_ready
                && (v4_candidates_valid || active || retain_selected_v4)) {
                buildV4IntentSet(
                    now_us,
                    v4_candidates_valid && epoch_candidates_available
                        ? m_v4_epoch_candidates
                        : output.decision.v4_candidates,
                    output);
            } else if (m_v4_cutover_ready) {
                // Once cut over, never fall back to a legacy/best-unsafe set.
                m_ownship_candidates_complete = false;
                m_ownship_candidate_count = 0;
                output.intent_packet_count = 0;
            }
        }
        if (measure) {
            const auto end = StoppedStageTiming::now();
            timing[timing_count++] = {now_us, m_selection_epoch,
                m_params.trajectory_refresh_period_us, begin, end, 1,
                static_cast<std::uint8_t>(output.intent_packet_count), output.intent_packet_count > 0, false};
        }
        trajectory_refreshed = true;
        do {
            m_next_trajectory_refresh_timestamp_us +=
                m_params.trajectory_refresh_period_us;
        } while (m_next_trajectory_refresh_timestamp_us <= now_us);
    }

    const bool coordination_committed = finalizePendingCoordination(output);
    const bool retry_return = recheck_return && frame_ready;
    if ((selection_due || selection_completed || trajectory_refreshed || coordination_committed
         || retry_return || retry_nominal)
        && m_has_selected_combination) {
        // AMAC peers need the latest nominal command and execution mode
        // for individual return checks. Publish these at the 20 Hz trajectory
        // refresh independently of any V4 shadow evaluator.
        const auto begin = measure ? StoppedStageTiming::now() : 0;
        // A selection result or peer agreement can arrive between trajectory
        // frames. In recovery mode the outgoing execution report and the
        // return check must refer to the same local instant. Never advance
        // the clock from a peer stamp or change the trajectory schedule.
        auto activation_us = now_us;
        if (m_params.recovery_mode != RecoveryMode::Disabled && now_us < due_time_us) {
            activation_us = due_time_us;
            // On missing input history the old state keeps its original
            // stamp. buildActivationSample rejects that mismatch, so neither
            // recovery nor release can be certified from the cached state.
            prepareStateAt(activation_us);
            m_last_processing_timestamp_us = activation_us;
            output.generated_timestamp_us = activation_us;
        }
        if (m_stopped_stage_timing && m_params.evaluation_clock)
            m_stopped_stage_timing->appendClock({frame, clock.reference_us, activation_us,
                m_latest_state_timestamp_us, clock.wall_us, clock.uncertainty_us, false, false});
        updateActivationState(activation_us, true, output);
        if (measure) {
            const auto end = StoppedStageTiming::now();
            timing[timing_count++] = {activation_us, m_selection_epoch, 0, begin, end, 3, 0, false, false};
        }
    }

    if (output.has_decision) {
        output.decision.command_execution_requested =
            m_activation_enabled.load(std::memory_order_acquire)
            && maneuverCommandExecutionRequested(
                m_params.execution_policy, output.decision);
        m_latest_selection_decision.command_execution_requested =
            output.decision.command_execution_requested;
    }
    if (output.intent_packet_count == kExhaustiveCandidatesPerAircraft
        && output.intent_packets[0].candidate_set_kind == estimation::CandidateSetKind::LegacyRoll
        && m_params.interaction_graph_params.enabled) {
        // Before the first commit m_current_best_id is the bootstrap level roll.
        const auto & decision = output.has_decision ? output.decision : m_latest_selection_decision;
        const auto chosen = decision.ownship_candidate_valid
            ? decision.ownship_candidate_id : m_current_best_id;
        for (const auto & candidate : output.intent_packets) {
            if (candidate.candidate_id != chosen) continue;
            auto packet = candidate;
            // Recovery announces a continuous command, not the latched emergency roll.
            const bool recovery = decision.recovery_active && decision.command_execution_requested
                && decision.coordination_qualified && decision.ownship_candidate_valid;
            if (recovery || candidate.planning_observation_us) {
                const auto * input = recovery ? &decision.ownship_input : m_candidate_table.find(chosen);
                if (!input || !m_sender.buildForCandidateInput(now_us, chosen, *input,
                        m_latest_state, m_latest_covariance, packet, m_selection_epoch)) break;
                packet.source_execution_input = candidate.source_execution_input;
                packet.source_execution_input_available = candidate.source_execution_input_available;
            }
            packet.candidate_set_size = 1;
            output.selected_refresh = packet;
            using State = estimation::SelectedManeuverState;
            if (decision.ownship_candidate_valid && decision.coordination_qualified) {
                output.selected_refresh_state = decision.command_execution_requested
                    ? (decision.recovery_active ? State::Recovering : State::Avoiding) : State::Standby;
            }
            break;
        }
    }
    bool output_queued = false;
    if (output.intent_packet_count > 0 || output.has_decision) {
        output_queued = publishOutput(output);
        if (output_queued && output.has_decision && m_on_coordination_ready
            && (coordination_committed || (selection_completed && output.decision.proposal_valid))) {
            m_on_coordination_ready();
        }
    }
    if (measure) {
        const bool selection_work_recorded = m_selection_snapshot_timing.has_value()
            || m_selection_apply_timing.has_value();
        for (auto * record : {&m_selection_snapshot_timing, &m_selection_apply_timing}) {
            if (*record) {
                (*record)->output_queued = output_queued;
                m_stopped_stage_timing->append(**record);
                record->reset();
            }
        }
        if (m_completed_selection_timing) {
            m_completed_selection_timing->output_queued = output_queued;
            m_stopped_stage_timing->append(*m_completed_selection_timing);
            m_completed_selection_timing.reset();
        }
        if (consumed_input || timing_count > 0 || selection_work_recorded) {
            pipeline.source_us = now_us;
            pipeline.end_ns = StoppedStageTiming::now();
            m_stopped_stage_timing->appendPipeline(pipeline);
        }
        for (std::size_t i = 0; i < timing_count; ++i) {
            timing[i].output_queued = output_queued;
            m_stopped_stage_timing->append(timing[i]);
        }
    }
    return consumed_input || selection_due || selection_completed || trajectory_refreshed
        || coordination_committed;
}

bool ManeuverSelectionWorker::prepareStateAt(std::uint64_t timestamp_us)
{
    if (!m_has_latest_belief || timestamp_us < m_latest_belief_timestamp_us
        || timestamp_us - m_latest_belief_sample_timestamp_us
            > m_params.maximum_belief_delay_us) {
        m_has_latest_state = false;
        return false;
    }
    auto state = m_latest_belief_state;
    auto covariance = m_latest_belief_covariance;
    if (timestamp_us > m_latest_belief_timestamp_us
        && !compensateUsingPublishedInputs(
            m_latest_belief_timestamp_us, timestamp_us, state, covariance)) {
        return false;
    }
    m_latest_state = state;
    m_latest_covariance = covariance;
    m_latest_state_timestamp_us = timestamp_us;
    m_latest_state_sample_timestamp_us = m_latest_belief_sample_timestamp_us;
    m_has_latest_state = true;
    return true;
}

bool ManeuverSelectionWorker::acceptOwnshipBelief(
    const ManeuverSelectionBeliefSnapshot & snapshot)
{
    if (!snapshot.valid || snapshot.timestamp_us < snapshot.timestamp_sample_us
        || snapshot.timestamp_us < m_latest_belief_timestamp_us) {
        return false;
    }
    const std::uint64_t delay_us =
        snapshot.timestamp_us - snapshot.timestamp_sample_us;
    if (delay_us > m_params.maximum_belief_delay_us) {
        return false;
    }

    estimation::PredictState state;
    estimation::PredictStateCovariance covariance;
    if (!m_uncertainty.initializeFromEstimatorBelief(
            snapshot.belief, state, covariance)) {
        return false;
    }

    if (!compensateUsingPublishedInputs(
            snapshot.timestamp_sample_us, snapshot.timestamp_us,
            state, covariance)) {
        return false;
    }

    m_latest_state = state;
    m_latest_covariance = covariance;
    m_latest_state_timestamp_us = snapshot.timestamp_us;
    m_latest_state_sample_timestamp_us = snapshot.timestamp_sample_us;
    m_has_latest_state = true;
    m_latest_belief_state = state;
    m_latest_belief_covariance = covariance;
    m_latest_belief_timestamp_us = snapshot.timestamp_us;
    m_latest_belief_sample_timestamp_us = snapshot.timestamp_sample_us;
    m_has_latest_belief = true;
    return true;
}

bool ManeuverSelectionWorker::acceptPublishedSetpoint(
    const ManeuverSelectionPublishedSetpointSnapshot & snapshot)
{
    if (snapshot.timestamp_us == 0
        || snapshot.timestamp_us < m_latest_published_input_timestamp_us) return false;
    m_latest_published_input_timestamp_us = snapshot.timestamp_us;
    PublishedInputEntry entry;
    static_cast<ManeuverSelectionPublishedSetpointSnapshot &>(entry) = snapshot;
    const auto & u = entry.input;
    entry.valid = entry.valid && std::isfinite(u.V_cmd) && u.V_cmd > 0.0
        && (std::isfinite(u.h_cmd) || std::isnan(u.h_cmd))
        && std::isfinite(u.h_dot_cmd) && std::isfinite(u.a_lat_cmd);
    m_nominal_published_us = entry.valid && !entry.avoidance ? snapshot.timestamp_us : 0;
    const auto record_execution = [&] {
        if (m_params.dcpa_use_execution_trajectory || m_params.active_switch_roll_check
            || m_params.slew_limited_return_enabled) {
            m_execution_commands[m_params.vehicle_id].observe({entry.timestamp_us, entry.input,
                static_cast<float>(entry.roll_setpoint_rad), entry.valid});
        }
    };
    if (m_published_input_count > 0) {
        auto & last = (*m_published_inputs)[(m_published_input_head
            + m_published_inputs->size() - 1) % m_published_inputs->size()];
        if (entry.timestamp_us < last.timestamp_us) return false;
        if (entry.timestamp_us == last.timestamp_us) {
            entry.roll_setpoint_rad = last.roll_setpoint_rad;
            last = entry;
            record_execution();
            return true;
        }
        entry.roll_setpoint_rad = last.valid
            ? m_predictor.rollSetpointAfter(last.roll_setpoint_rad, last.input,
                static_cast<double>(entry.timestamp_us-last.timestamp_us)*1.0e-6)
            : (m_has_latest_state ? m_latest_state.phi : 0.0);
        const auto & previous = last.input;
        if (entry.valid == last.valid && (!entry.valid
            || (u.V_cmd == previous.V_cmd
                && (u.h_cmd == previous.h_cmd
                    || (std::isnan(u.h_cmd) && std::isnan(previous.h_cmd)))
                && u.h_dot_cmd == previous.h_dot_cmd
                && u.a_lat_cmd == previous.a_lat_cmd))) {
            record_execution();
            return true; // The separate belief history only needs command changes.
        }
    }
    record_execution();
    (*m_published_inputs)[m_published_input_head] = entry;
    m_published_input_head =
        (m_published_input_head + 1) % m_published_inputs->size();
    m_published_input_count = std::min(
        m_published_input_count + 1, m_published_inputs->size());
    return true;
}

bool ManeuverSelectionWorker::compensateUsingPublishedInputs(
    std::uint64_t start_us, std::uint64_t end_us,
    estimation::PredictState & state,
    estimation::PredictStateCovariance & covariance)
{
    const PublishedInputEntry * held = nullptr;
    auto cursor_us = start_us;
    const auto oldest = (m_published_input_head + m_published_inputs->size()
        - m_published_input_count) % m_published_inputs->size();
    const auto advance = [&](std::uint64_t until_us) {
        if (held && held->valid && cursor_us == start_us) {
            state.phi_setpoint = m_predictor.rollSetpointAfter(
                held->roll_setpoint_rad, held->input,
                static_cast<double>(start_us-held->timestamp_us)*1.0e-6);
        }
        if (until_us == cursor_us) return true;
        if (!held || !held->valid) return false;
        return m_uncertainty.compensateFusionHorizonDelay(
            m_predictor, held->input,
            static_cast<double>(until_us - cursor_us) * 1.0e-6,
            state, covariance);
    };
    for (std::size_t i = 0; i < m_published_input_count; ++i) {
        const auto & entry = (*m_published_inputs)[
            (oldest + i) % m_published_inputs->size()];
        if (entry.timestamp_us <= start_us) {
            held = &entry;
        } else if (entry.timestamp_us < end_us) {
            if (!advance(entry.timestamp_us)) return false;
            cursor_us = entry.timestamp_us;
            held = &entry;
        } else {
            break;
        }
    }
    return advance(end_us);
}

bool ManeuverSelectionWorker::publishedInputAt(
    std::uint64_t timestamp_us, estimation::PredictInput & input) const noexcept
{
    if (m_latest_published_input_timestamp_us < timestamp_us
        && timestamp_us - m_latest_published_input_timestamp_us
            > m_params.maximum_belief_delay_us) {
        return false;
    }
    for (std::size_t offset = 0; offset < m_published_input_count; ++offset) {
        const auto & entry = (*m_published_inputs)[(m_published_input_head
            + m_published_inputs->size() - 1 - offset) % m_published_inputs->size()];
        if (entry.timestamp_us <= timestamp_us) {
            if (!entry.valid) return false;
            input = entry.input;
            return true;
        }
    }
    return false;
}

bool ManeuverSelectionWorker::acceptAirspeed(
    const ManeuverSelectionAirspeedSnapshot & snapshot)
{
    if (m_has_latest_airspeed
        && snapshot.timestamp_us < m_latest_airspeed.timestamp_us) {
        return false;
    }
    m_latest_airspeed = snapshot;
    m_has_latest_airspeed = true;
    return true;
}

bool ManeuverSelectionWorker::acceptNominalSetpoint(
    const ManeuverSelectionNominalSetpointSnapshot & snapshot)
{
    if (m_has_latest_nominal
        && snapshot.timestamp_us < m_latest_nominal.timestamp_us) {
        return false;
    }
    m_latest_nominal = snapshot;
    m_has_latest_nominal = true;
    return true;
}

bool ManeuverSelectionWorker::acceptRemoteCandidateSet(
    const RemoteTrajectoryCandidateSet & completed)
{
    const int remote_vehicle_id = completed.vehicle_id;
    if (remote_vehicle_id < 0 || remote_vehicle_id >= m_params.total_agent_count
        || remote_vehicle_id == m_params.vehicle_id || completed.count == 0
        || completed.count != completed.expected_count
        || completed.count > kExhaustiveCandidatesPerAircraft) {
        return false;
    }
    const auto index = static_cast<std::size_t>(remote_vehicle_id);
    const bool forecast = completed.candidates[0].planning_observation_us != 0;
    if (forecast) {
        const auto observation = completed.source_timestamp_us;
        const auto target = completed.candidates[0].source_timestamp_us;
        if (!m_upcoming_plan || completed.count != kExhaustiveCandidatesPerAircraft
            || target <= observation || target % m_params.candidate_refresh_period_us != 0
            || target - observation > m_params.coordination_delay_us
            || observation / m_params.candidate_refresh_period_us != completed.selection_epoch)
            return false;
    }
    const auto record_execution = [&] {
        if (forecast) return;
        if (!m_params.dcpa_use_execution_trajectory && !m_params.active_switch_roll_check) return;
        const auto & intent = completed.candidates[0];
        m_execution_commands[index].observe({intent.source_timestamp_us, intent.source_execution_input,
            intent.cone.front().mean.phi_setpoint, intent.source_execution_input_available});
    };
    if (completed.count == 1
        && completed.candidate_set_kind == estimation::CandidateSetKind::LegacyRoll) {
        auto & live = m_live_peer_intents[index];
        if (!m_params.exhaustive_test_mode || !completed.source_timestamp_us
            || (live.valid && (completed.selection_epoch < live.intent.selection_epoch
                || completed.source_timestamp_us <= live.intent.source_timestamp_us))) return false;
        record_execution();
        live.intent = completed.candidates[0];
        live.valid = true;
        if (auto * frame = candidateFrameFor(completed.source_timestamp_us, completed.selection_epoch)) {
            if (!(frame->ready_mask & (1U << index)))
                frame->execution[index] = estimation::TrajectoryExecutionSample::from(live.intent);
        }
        return true;
    }
    RemoteCandidateCache & remote_cache = m_remote_caches[index];
    const bool current_complete = remote_cache.count > 0
        && remote_cache.count == remote_cache.expected_count;
    if (current_complete
        && (completed.selection_epoch < remote_cache.selection_epoch
            || (completed.selection_epoch == remote_cache.selection_epoch
                && completed.source_timestamp_us < remote_cache.source_timestamp_us))) {
        return false;
    }
    const bool set_key_changed = remote_cache.selection_epoch != completed.selection_epoch
        || remote_cache.source_timestamp_us != completed.source_timestamp_us
        || remote_cache.candidate_set_kind != completed.candidate_set_kind;
    const RemoteDecisionCache & peer = m_remote_decision_caches[index];
    const auto retain_selected = [&](const RemoteCandidateCache & cache) {
        if (!peer.valid || !peer.decision.coordination_qualified
            || !peer.decision.ownship_candidate_valid) return;
        const auto selected_id = peer.decision.ownship_candidate_id;
        const auto revision = peer.decision.selected_candidate_input_revisions[index];
        const auto end = cache.candidates.begin() + cache.count;
        const auto selected = std::find_if(cache.candidates.begin(), end,
            [selected_id, revision](const auto & candidate) {
                return candidate.candidate_id == selected_id
                    && candidate.candidate_input_revision == revision;
            });
        if (selected != end) {
            m_remote_selected_caches[index].intent = *selected;
            m_remote_selected_caches[index].valid = true;
        }
    };
    if (current_complete && set_key_changed) {
        m_remote_previous_caches[index] = remote_cache;
        retain_selected(remote_cache);
    }
    record_execution();
    remote_cache = completed;
    if (completed.selected_candidate_id) {
        auto & live = m_live_peer_intents[index];
        const auto & selected = completed.candidates[*completed.selected_candidate_id];
        if (selected.candidate_id == *completed.selected_candidate_id
            && (!live.valid || live.intent.source_timestamp_us < completed.source_timestamp_us)) {
            live.intent = selected;
            live.valid = true;
        }
    }
    if (completed.count == kExhaustiveCandidatesPerAircraft
        && completed.candidate_set_kind == estimation::CandidateSetKind::LegacyRoll)
        rememberCommonCandidates(index, completed.source_timestamp_us, completed.selection_epoch, completed.candidates);
    freezeRemoteCertificationCandidatesForCurrentEpoch(remote_vehicle_id);
    retain_selected(remote_cache);
    return true;
}

void ManeuverSelectionWorker::freezeRemoteCertificationCandidatesForCurrentEpoch(
    int remote_vehicle_id)
{
    if (!m_epoch_certification_candidate_sets
        || remote_vehicle_id < 0
        || remote_vehicle_id >= m_params.total_agent_count
        || remote_vehicle_id == m_params.vehicle_id) {
        return;
    }
    const std::uint64_t delivery_budget_us =
        3 * m_params.trajectory_refresh_period_us;
    const std::uint64_t freeze_offset_us =
        m_params.coordination_delay_us > delivery_budget_us
        ? m_params.coordination_delay_us - delivery_budget_us
        : 0;
    const std::uint64_t freeze_cutoff_timestamp_us =
        m_epoch_generation_timestamp_us + freeze_offset_us;
    const std::size_t remote_index = static_cast<std::size_t>(
        remote_vehicle_id);
    const RemoteCandidateCache * selected_cache = nullptr;
    for (const RemoteCandidateCache * cache : {
            &m_remote_caches[remote_index],
            &m_remote_previous_caches[remote_index]}) {
        if (cache->selection_epoch != m_selection_epoch
            || cache->candidate_set_kind
                != estimation::CandidateSetKind::LegacyRoll
            || cache->count != kExhaustiveCandidatesPerAircraft
            || cache->source_timestamp_us > freeze_cutoff_timestamp_us) {
            continue;
        }
        if (selected_cache == nullptr
            || cache->source_timestamp_us
                > selected_cache->source_timestamp_us) {
            selected_cache = cache;
        }
    }
    if (selected_cache == nullptr) {
        return;
    }
    if (m_epoch_certification_candidate_ready[remote_index]
        && selected_cache->source_timestamp_us
            <= (*m_epoch_certification_candidate_sets)[remote_index][0]
                .source_timestamp_us) {
        return;
    }
    (*m_epoch_certification_candidate_sets)[remote_index] =
        selected_cache->candidates;
    m_epoch_certification_candidate_counts[remote_index] =
        selected_cache->count;
    m_epoch_certification_candidate_ready[remote_index] = true;
}

bool ManeuverSelectionWorker::acceptRemoteDecision(
    int remote_vehicle_id,
    const ManeuverSelectionPeerDecision & decision)
{
    if (remote_vehicle_id < 0
        || remote_vehicle_id >= m_params.total_agent_count
        || remote_vehicle_id == m_params.vehicle_id
        || decision.vehicle_id != remote_vehicle_id
        || (decision.local_activation_request_timestamp_us != 0
            && (decision.activation_timestamp_us == 0
                || decision.local_activation_request_timestamp_us
                    < decision.activation_timestamp_us))) {
        return false;
    }
    const auto candidatesValid = [this](
                                      const std::array<
                                          std::uint8_t,
                                          kMaximumSelectionAircraft> & ids,
                                      std::uint32_t valid_mask) {
        for (int aircraft = 0;
             aircraft < m_params.total_agent_count; ++aircraft) {
            const std::size_t aircraft_index =
                static_cast<std::size_t>(aircraft);
            if (candidateIsValid(valid_mask, aircraft_index)
                && ids[aircraft_index]
                >= estimation::kManeuverCandidateCount) {
                return false;
            }
        }
        return true;
    };
    const std::uint32_t allowed_mask = candidateMaskForAircraftCount(
        static_cast<std::size_t>(m_params.total_agent_count));
    if ((decision.selected_candidate_valid_mask & ~allowed_mask) != 0U
        || (decision.proposed_candidate_valid_mask & ~allowed_mask) != 0U
        || (decision.ownship_candidate_valid
            && decision.ownship_candidate_id
                >= estimation::kManeuverCandidateCount)
        || (decision.v4_control_architecture
                != V4ControlArchitecture::LegacySafeControlSet
            && decision.v4_control_architecture
                != V4ControlArchitecture::ClosedFormBackupModeB)
        || !candidatesValid(
            decision.selected_candidate_ids,
            decision.selected_candidate_valid_mask)
        || (decision.proposal_valid
            && !candidatesValid(
                decision.proposed_candidate_ids,
                decision.proposed_candidate_valid_mask))
        || (decision.proposal_valid
            && decision.proposed_component_graph
            && (decision.proposed_candidate_library_hash == 0
                || decision.proposed_graph_hash == 0
                || decision.proposed_component_hash == 0
                || decision.proposed_component_solution_hash == 0))) {
        return false;
    }
    const auto v4RolesValid = [this](
                                      const std::array<
                                          std::uint8_t,
                                          kMaximumSelectionAircraft> & ids) {
        for (int aircraft = 0;
             aircraft < m_params.total_agent_count; ++aircraft) {
            if (ids[static_cast<std::size_t>(aircraft)]
                >= kMaximumSafeControlCandidates) {
                return false;
            }
        }
        return true;
    };
    if ((decision.selected_v4_cutover
            && !v4RolesValid(decision.selected_candidate_ids))
        || (decision.proposal_valid && decision.proposed_v4_cutover
            && !v4RolesValid(decision.proposed_candidate_ids))) {
        return false;
    }
    const std::size_t remote_index = static_cast<std::size_t>(
        remote_vehicle_id);
    const bool selected_ownship_bit = candidateIsValid(
        decision.selected_candidate_valid_mask, remote_index);
    if (selected_ownship_bit != decision.ownship_candidate_valid
        || (decision.coordination_qualified
            && (!selected_ownship_bit
                || decision.selected_candidate_ids[remote_index]
                    != decision.ownship_candidate_id
                || decision.selected_candidate_input_revisions[remote_index]
                    == 0))) {
        return false;
    }

    RemoteDecisionCache & cache = m_remote_decision_caches[
        static_cast<std::size_t>(remote_vehicle_id)];
    if (cache.valid
        && decision.proposal_epoch < cache.decision.proposal_epoch) {
        return false;
    }
    // A delayed active heartbeat cannot reopen an ended episode. The start
    // timestamp is already present in the wire message and is stable across
    // maneuver switches. No extra packet or acknowledgement is needed.
    const bool stale_activation_status =
        m_params.interaction_graph_params.enabled
        && m_params.execution_policy == ManeuverExecutionPolicy::AmacAdThreshold
        && cache.valid
        && (decision.activation_timestamp_us
                < cache.decision.activation_timestamp_us
            || (decision.activation_requested
                && decision.activation_timestamp_us != 0
                && decision.activation_timestamp_us
                    <= cache.activation_ended_through_us));
    const auto previous_activation_timestamp =
        cache.decision.activation_timestamp_us;
    const bool previous_activation_requested = cache.decision.activation_requested;
    const auto previous_local_request_timestamp =
        cache.decision.local_activation_request_timestamp_us;
    const bool retain_bootstrap_readiness = cache.valid
        && cache.decision.v4_cutover_candidate_ready
        && !cache.decision.selected_v4_cutover
        && !decision.selected_v4_cutover
        && cache.decision.v4_control_architecture
            == decision.v4_control_architecture;
    if (!stale_activation_status && !decision.activation_requested) {
        cache.activation_ended_through_us = std::max(
            cache.activation_ended_through_us, decision.activation_timestamp_us);
        cache.local_activation_request_consumed_through_us = std::max(
            cache.local_activation_request_consumed_through_us,
            decision.local_activation_request_timestamp_us);
    }
    cache.decision = decision;
    if (stale_activation_status) {
        // Preserve episode ordering without dropping an otherwise valid
        // proposal carried by this message.
        cache.decision.activation_timestamp_us = previous_activation_timestamp;
        cache.decision.activation_requested = previous_activation_requested;
        cache.decision.activation_just_started = false;
        cache.decision.local_activation_request_timestamp_us =
            previous_local_request_timestamp;
    } else if (decision.activation_timestamp_us == previous_activation_timestamp) {
        // A delayed peer-only heartbeat must not erase a local request that
        // originated later within the same execution episode.
        cache.decision.local_activation_request_timestamp_us = std::max(
            previous_local_request_timestamp,
            decision.local_activation_request_timestamp_us);
    }
    // Readiness advertises that this peer has demonstrated the selected V4
    // architecture, not that its latest 20 Hz diagnostic sample is a command.
    // Retain that capability across transient missing/stale intent samples.
    // The local candidate must still be valid at the instant the barrier opens,
    // and normal proposal consensus still gates actual command execution.
    cache.decision.v4_cutover_candidate_ready =
        decision.v4_cutover_candidate_ready || retain_bootstrap_readiness;
    cache.valid = true;
    if (m_params.execution_policy
        == ManeuverExecutionPolicy::HorizonGatedV4) {
        rollupV4HorizonGate(m_latest_state_timestamp_us);
    }
    if (decision.coordination_qualified
        && decision.ownship_candidate_valid) {
        const auto find_selected = [remote_index, &decision](
                                       const RemoteCandidateCache & candidate_cache)
            -> const estimation::ReceivedTrajectoryIntent * {
            if (candidate_cache.count == 0
                || candidate_cache.count != candidate_cache.expected_count) {
                return nullptr;
            }
            const auto found = std::find_if(
                candidate_cache.candidates.begin(),
                candidate_cache.candidates.begin()
                    + static_cast<std::ptrdiff_t>(candidate_cache.count),
                [remote_index, &decision](const auto & candidate) {
                    return candidate.candidate_id
                            == decision.ownship_candidate_id
                        && candidate.candidate_input_revision
                            == decision.selected_candidate_input_revisions[
                                remote_index];
                });
            return found == candidate_cache.candidates.begin()
                    + static_cast<std::ptrdiff_t>(candidate_cache.count)
                ? nullptr
                : &(*found);
        };
        for (const RemoteCandidateCache * candidate_cache : {
                 &m_remote_caches[remote_index],
                 &m_remote_previous_caches[remote_index]}) {
            if (const auto * selected = find_selected(*candidate_cache)) {
                m_remote_selected_caches[remote_index].intent = *selected;
                m_remote_selected_caches[remote_index].valid = true;
                break;
            }
        }
    }
    return true;
}

void ManeuverSelectionWorker::recordBudgetTrace(ManeuverBudgetTrace trace)
{
    if (!m_budget_records) return;
    stampBudgetTrace(trace);
    trace.vehicle_id = m_params.vehicle_id;
    trace.state_timestamp_us = m_latest_state_timestamp_us;
    trace.state_sample_timestamp_us = m_latest_state_sample_timestamp_us;
    trace.dropped_trace_count = m_budget_records->dropped;
    m_budget_records->append(trace);
}

bool ManeuverSelectionWorker::publishOutput(
    const ManeuverSelectionWorkerOutput & output) noexcept
{
    if (!m_output_queue.try_push(output)) {
        m_dropped_outputs.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

const char * v4ShadowEvaluationStatusName(
    V4ShadowEvaluationStatus status) noexcept
{
    switch (status) {
    case V4ShadowEvaluationStatus::Disabled:
        return "disabled";
    case V4ShadowEvaluationStatus::MissingPeerDecision:
        return "missing_peer_decision";
    case V4ShadowEvaluationStatus::MissingPeerIntent:
        return "missing_peer_intent";
    case V4ShadowEvaluationStatus::FuturePeerIntent:
        return "future_peer_intent";
    case V4ShadowEvaluationStatus::StalePeerIntent:
        return "stale_peer_intent";
    case V4ShadowEvaluationStatus::InvalidPeerIntent:
        return "invalid_peer_intent";
    case V4ShadowEvaluationStatus::CoreEvaluated:
        return "core_evaluated";
    case V4ShadowEvaluationStatus::CandidateGenerationFailed:
        return "candidate_generation_failed";
    }
    return "unknown";
}

const char * v4SnapshotStatusName(V4SnapshotStatus status) noexcept
{
    switch (status) {
    case V4SnapshotStatus::Missing:
        return "missing";
    case V4SnapshotStatus::Valid:
        return "valid";
    case V4SnapshotStatus::Invalid:
        return "invalid";
    case V4SnapshotStatus::Future:
        return "future";
    case V4SnapshotStatus::Stale:
        return "stale";
    }
    return "unknown";
}

const char * v4AirspeedSourceName(V4AirspeedSource source) noexcept
{
    switch (source) {
    case V4AirspeedSource::Unavailable:
        return "unavailable";
    case V4AirspeedSource::ActualTas:
        return "actual_tas";
    case V4AirspeedSource::TrimFallback:
        return "trim_fallback";
    }
    return "unknown";
}

}  // namespace collision_avoidance::selection
