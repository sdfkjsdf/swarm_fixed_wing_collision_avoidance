#include "ManeuverSelectionWorkerInternal.hpp"

#include <algorithm>
#include <chrono>

namespace collision_avoidance::selection
{
ManeuverSelectionWorker::CommonCandidateFrame * ManeuverSelectionWorker::candidateFrameFor(
    std::uint64_t stamp, std::uint64_t epoch)
{
    if (m_common_candidate_frames.empty() || !stamp) return nullptr;
    auto & frame = m_common_candidate_frames[(stamp / m_params.trajectory_refresh_period_us)
        % m_common_candidate_frames.size()];
    if (stamp < frame.stamp) return nullptr;
    if (frame.stamp != stamp) {
        frame.stamp = stamp;
        frame.epoch = epoch;
        frame.ready_mask = 0;
        frame.execution.fill({});
    }
    return epoch == frame.epoch ? &frame : nullptr;
}

void ManeuverSelectionWorker::rememberCommonCandidates(std::size_t aircraft, std::uint64_t stamp,
    std::uint64_t epoch, const ExhaustiveCandidateIntentSet & candidates)
{
    if (auto * frame = candidateFrameFor(stamp, epoch)) {
        if (m_upcoming_plan && (frame->ready_mask & (1U << aircraft))) return;
        frame->candidates[aircraft] = candidates;
        if (!candidates[0].planning_observation_us)
            frame->execution[aircraft] = estimation::TrajectoryExecutionSample::from(candidates[0]);
        frame->ready_mask |= 1U << aircraft;
    }
}

bool ManeuverSelectionWorker::collectPlanInputs(std::uint64_t target, std::uint64_t cutoff, PlanSources & sources,
    ManeuverEvaluationRequest * request) const
{
    sources.fill(0);
    // Each sender emits at most one immutable library per observation. Take its
    // newest revision for this decision, independently of packet arrival order.
    for (int i = 0; i < m_params.total_agent_count; ++i) {
        const CommonCandidateFrame * newest = nullptr;
        for (const auto & frame : m_common_candidate_frames) {
            if (frame.epoch != m_selection_epoch || !(frame.ready_mask & (1U << i))
                || frame.stamp > cutoff || frame.stamp >= target || (newest && frame.stamp <= newest->stamp)) continue;
            newest = &frame;
        }
        if (!newest) return false;
        const auto & candidate = newest->candidates[i][0];
        if (candidate.planning_observation_us != newest->stamp || candidate.source_timestamp_us != target
            || (target - newest->stamp) * 1e-6 > m_params.evaluator_params.stale_timeout_s) return false;
        // A newer single-curve report may arrive before its seven decoded
        // candidates. A changed held input invalidates the old forecast.
        for (const auto & frame : m_common_candidate_frames) {
            const auto & live = frame.execution[i];
            if (frame.epoch == m_selection_epoch && frame.stamp > newest->stamp && frame.stamp <= cutoff && frame.stamp < target
                && live.source_timestamp_us == frame.stamp && (!live.input_available
                    || !estimation::sameInput(live.input, candidate.source_execution_input))) return false;
        }
        sources[i] = newest->stamp;
        if (request) {
            request->candidates[i] = newest->candidates[i];
            request->counts[i] = kExhaustiveCandidatesPerAircraft;
            request->graph.candidate_counts[i] = kExhaustiveCandidatesPerAircraft;
            request->graph.candidate_ready_mask |= 1U << i;
            request->graph.candidate_source_timestamps_us[i] = newest->stamp;
        }
    }
    return true;
}

void ManeuverSelectionWorker::prepareUpcomingPlan(std::uint64_t frame, bool inline_evaluation)
{
    if (!m_candidate_set_initialized || m_epoch_evaluated) return;
    const auto target = m_epoch_generation_timestamp_us + m_params.coordination_delay_us;
    if (frame >= target) return;
    auto & plan = *m_upcoming_plan;
    PlanSources sources{};
    const bool complete = collectPlanInputs(target, frame, sources);
    if (plan.submitted_target == target && complete && plan.submitted == sources) {
        plan.ready_before_boundary = m_evaluation_worker.readyResult() != nullptr;
        return;
    }
    plan.ready_before_boundary = false;
    if (m_evaluation_worker.readyResult()) {
        m_evaluation_worker.release();
        plan.submitted_target = 0;
    }
    if (!complete || m_evaluation_worker.busy()) return;
    ManeuverSelectionWorkerOutput unused;
    plan.snapshot_cutoff = frame;
    submitSelectionEvaluation(target, unused);
    plan.submitted_target = target;
    plan.submitted = sources;
    if (inline_evaluation) {
        m_evaluation_worker.processOneForTest();
        plan.ready_before_boundary = m_evaluation_worker.readyResult() != nullptr;
    }
}

void ManeuverSelectionWorker::prepareInteractionGraph(ManeuverEvaluationRequest & request)
{
    auto & diagnostics = request.graph;
    diagnostics.vehicle_id = m_params.vehicle_id;
    diagnostics.enabled = true;
    diagnostics.dropped_ownship_belief_count =
        m_dropped_ownship_beliefs.load(std::memory_order_relaxed);
    diagnostics.dropped_remote_intent_count =
        m_dropped_remote_intents.load(std::memory_order_relaxed);
    diagnostics.dropped_remote_decision_count =
        m_dropped_remote_decisions.load(std::memory_order_relaxed);
    const std::size_t aircraft_count = static_cast<std::size_t>(
        m_params.total_agent_count);
    if (m_upcoming_plan) {
        PlanSources sources{};
        request.complete = collectPlanInputs(request.timestamp_us, m_upcoming_plan->snapshot_cutoff, sources, &request);
        return;
    }
    if (!m_common_candidate_frames.empty()) {
        const auto required = (1U << aircraft_count) - 1;
        const CommonCandidateFrame * newest = nullptr;
        const CommonCandidateFrame * complete = nullptr;
        for (const auto & frame : m_common_candidate_frames) {
            if (!frame.ready_mask || frame.epoch != request.epoch || frame.stamp > request.timestamp_us) continue;
            if (!newest || frame.stamp > newest->stamp) newest = &frame;
            if (frame.ready_mask == required && (!complete || frame.stamp > complete->stamp))
                complete = &frame;
        }
        request.complete = complete != nullptr;
        const auto * observed = complete ? complete : newest;
        if (!observed) return;
        diagnostics.candidate_ready_mask = observed->ready_mask;
        for (std::size_t i = 0; i < aircraft_count; ++i) {
            if (!(observed->ready_mask & (1U << i))) continue;
            diagnostics.candidate_counts[i] = kExhaustiveCandidatesPerAircraft;
            diagnostics.candidate_source_timestamps_us[i] = observed->stamp;
        }
        if (complete) {
            request.candidates = complete->candidates;
            for (std::size_t i = 0; i < aircraft_count; ++i) {
                const auto & original = complete->execution[i];
                const auto * latest = &original;
                bool held_input_changed = false;
                for (const auto & frame : m_common_candidate_frames) {
                    const auto & sample = frame.execution[i];
                    if (frame.epoch != request.epoch || sample.source_timestamp_us <= complete->stamp
                        || sample.source_timestamp_us > request.timestamp_us) continue;
                    if (sample.source_timestamp_us > latest->source_timestamp_us) latest = &sample;
                    if (sample.input_available != original.input_available
                        || (sample.input_available && !estimation::sameInput(sample.input, original.input)))
                        held_input_changed = true;
                }
                // A turn away and back still changes position and bank. Use the
                // newest causal state/P after any observed change in this gap.
                if (held_input_changed) {
                    request.execution_updates[i] = *latest;
                    diagnostics.candidate_source_timestamps_us[i] = latest->source_timestamp_us;
                }
            }
            std::fill_n(request.counts.begin(), aircraft_count, kExhaustiveCandidatesPerAircraft);
        }
        return;
    }
    for (std::size_t aircraft = 0; aircraft < aircraft_count; ++aircraft) {
        if (m_epoch_certification_candidate_ready[aircraft]) {
            diagnostics.candidate_ready_mask |= (1U << aircraft);
            diagnostics.candidate_counts[aircraft] = static_cast<std::uint8_t>(
                m_epoch_certification_candidate_counts[aircraft]);
            if (m_epoch_certification_candidate_sets) {
                diagnostics.candidate_source_timestamps_us[aircraft] =
                    (*m_epoch_certification_candidate_sets)[aircraft][0]
                        .source_timestamp_us;
            }
            continue;
        }
        if (aircraft == static_cast<std::size_t>(m_params.vehicle_id)) {
            diagnostics.candidate_counts[aircraft] =
                static_cast<std::uint8_t>(m_ownship_candidate_count);
            if (m_ownship_candidate_count > 0) {
                diagnostics.candidate_source_timestamps_us[aircraft] =
                    m_ownship_candidates[0].source_timestamp_us;
            }
            continue;
        }
        const auto recordObservedCache = [
            this, &diagnostics, aircraft](const RemoteCandidateCache & cache) {
            if (cache.selection_epoch != m_selection_epoch
                || cache.count == 0
                || cache.source_timestamp_us
                    < diagnostics.candidate_source_timestamps_us[aircraft]) {
                return;
            }
            diagnostics.candidate_counts[aircraft] =
                static_cast<std::uint8_t>(cache.count);
            diagnostics.candidate_source_timestamps_us[aircraft] =
                cache.source_timestamp_us;
        };
        recordObservedCache(m_remote_caches[aircraft]);
        // Partial reconstruction belongs to the remote worker. Diagnostics
        // here describe complete sets available to the selection state owner.
    }
    const bool frozen_library_complete =
        m_epoch_certification_candidate_sets != nullptr
        && std::all_of(
            m_epoch_certification_candidate_ready.begin(),
            m_epoch_certification_candidate_ready.begin()
                + static_cast<std::ptrdiff_t>(aircraft_count),
            [](bool ready) { return ready; })
        && std::all_of(
            m_epoch_certification_candidate_counts.begin(),
            m_epoch_certification_candidate_counts.begin()
                + static_cast<std::ptrdiff_t>(aircraft_count),
            [](std::size_t count) {
                return count == kExhaustiveCandidatesPerAircraft;
            });

    request.complete = frozen_library_complete;
    if (frozen_library_complete) {
        request.candidates = *m_epoch_certification_candidate_sets;
        request.counts = m_epoch_certification_candidate_counts;
    }
}
void ManeuverSelectionWorker::publishPendingInteractionGraphDiagnostics()
    noexcept
{
    if (!m_pending_interaction_graph_diagnostics) {
        return;
    }
    if (m_graph_records) {
        const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        m_graph_records->append({static_cast<std::uint64_t>(wall),
                                 *m_pending_interaction_graph_diagnostics});
    }
    m_pending_interaction_graph_diagnostics.reset();
}


}  // namespace collision_avoidance::selection
