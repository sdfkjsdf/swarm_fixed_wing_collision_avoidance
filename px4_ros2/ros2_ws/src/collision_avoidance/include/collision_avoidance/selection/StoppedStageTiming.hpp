#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <ostream>

namespace collision_avoidance::selection
{
struct StageTimingRecord
{
    std::uint64_t source_us{0}, epoch{0}, period_us{0}, start_ns{0}, end_ns{0};
    std::uint8_t stage{0}, candidate_count{0};
    bool result_available{false}, output_queued{false};
};

// Diagnostic clocks only, never control inputs.
struct BeliefArrivalTiming
{
    std::uint64_t callback_ns{0}, callback_wall_ns{0}, middleware_received_ns{0};
};
struct BeliefTimingRecord
{
    std::uint64_t source_us{0}, sample_us{0};
    BeliefArrivalTiming arrival{};
    std::uint64_t enqueue_ns{0}, dispatch_ns{0}, accepted_ns{0};
    bool accepted{false};
};
// Captured by the state owner, before the activation checks. One row per peer.
struct PeerClockObservation
{
    int peer{};
    std::uint64_t decision_us{}, evaluation_ns{}, evaluation_wall_ns{};
    std::uint64_t belief_us{}, belief_enqueue_ns{}, peer_report_us{}, peer_nominal_us{};
    std::uint64_t peer_callback_ns{}, peer_callback_wall_ns{}, peer_state_us{};
};
struct EvaluationClockRecord
{
    std::uint64_t scheduled_us{}, reference_us{}, applied_us{}, state_us{};
    std::int64_t wall_us{}, uncertainty_us{};
    bool fault{}, observed_only{};
};
struct PipelineTimingRecord
{
    std::uint64_t source_us{0}, start_ns{0}, drain_end_ns{0}, end_ns{0};
    // With [stop-remote-worker], remote_processing is complete-set installation
    // on the state owner, not the concurrent reconstruction/covariance work.
    std::uint64_t remote_processing_ns{0}, belief_processing_ns{0};
    std::uint32_t input_count{0}, remote_count{0}, belief_count{0};
};

// Single writer while running. No reader until the owning worker has joined.
// Allocated/value-initialized once before start; no transport or locking here.
struct StoppedStageTiming
{
    // A full 20-minute sweep records 20 Hz trajectories, 4 Hz selections,
    // coordination updates and activation checks. Allocated only with timing enabled.
    static constexpr std::size_t capacity = 131072;
    std::array<StageTimingRecord, capacity> records{};
    std::size_t size{0};
    std::uint64_t dropped{0};
    // Bounded, pre-touched; idle polls are not retained. No live consumer.
    static constexpr std::size_t pipeline_capacity = 131072;
    static constexpr std::size_t belief_capacity = 32768;
    std::array<PipelineTimingRecord, pipeline_capacity> pipelines{};
    std::array<BeliefTimingRecord, belief_capacity> beliefs{};
    std::size_t pipeline_size{0}, belief_size{0};
    std::uint64_t pipeline_dropped{0}, belief_dropped{0};

    struct ExecutionCheck {
        std::uint64_t frame{}, command_stamp{};
        const char * reason{};
        int aircraft{};
        double held_range{};
    };
    std::array<ExecutionCheck, belief_capacity> execution_checks{};
    std::size_t execution_count{}, execution_dropped{};
    void appendExecution(ExecutionCheck check) noexcept
    {
        if (execution_count < execution_checks.size()) execution_checks[execution_count++] = check;
        else ++execution_dropped;
    }
    std::array<EvaluationClockRecord, capacity> clock_records{};
    std::size_t clock_count{}, clock_dropped{};
    void appendClock(const EvaluationClockRecord & r) noexcept
    {
        if (clock_count == capacity) { ++clock_dropped; return; }
        clock_records[clock_count++] = r;
    }

    std::array<PeerClockObservation, capacity> peer_clocks{};
    std::size_t peer_clock_count{};
    std::uint64_t peer_clock_dropped{};
    void appendPeerClock(const PeerClockObservation & r) noexcept
    {
        if (peer_clock_count == capacity) { ++peer_clock_dropped; return; }
        peer_clocks[peer_clock_count++] = r;
    }
    static std::uint64_t wallNow() noexcept
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
    }
    static std::uint64_t now() noexcept
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void append(const StageTimingRecord & record) noexcept
    {
        if (size == capacity) { ++dropped; return; }
        records[size++] = record;
    }
    void appendPipeline(const PipelineTimingRecord & record) noexcept
    {
        if (pipeline_size == pipeline_capacity) { ++pipeline_dropped; return; }
        pipelines[pipeline_size++] = record;
    }
    void appendBelief(const BeliefTimingRecord & record) noexcept
    {
        if (belief_size == belief_capacity) { ++belief_dropped; return; }
        beliefs[belief_size++] = record;
    }
    // Caller must have stopped/joined the worker; not a live logging API.
    // v1: serial stages 1/2/3. v2: selection kernel (2) may overlap the owner;
    // snapshot preparation (4) and result application (5) stay on the owner.
    void write(std::ostream & out, int vehicle, unsigned version = 1) const
    {
        out << "[stop-stage-begin]," << version << ',' << vehicle << ',' << size << ',' << dropped << '\n';
        for (std::size_t i = 0; i < size; ++i) {
            const auto & r = records[i];
            out << "[stop-stage]," << unsigned(r.stage) << ',' << r.source_us << ','
                << r.epoch << ',' << r.period_us << ',' << r.start_ns << ',' << r.end_ns
                << ',' << unsigned(r.candidate_count) << ',' << r.result_available
                << ',' << r.output_queued << '\n';
        }
        out << "[stop-stage-end]," << vehicle << ',' << size << '\n';
        out << "[stop-pipeline-begin],1," << vehicle << ',' << pipeline_size << ','
            << pipeline_dropped << ',' << belief_size << ',' << belief_dropped << '\n';
        for (std::size_t i = 0; i < pipeline_size; ++i) {
            const auto & r = pipelines[i];
            out << "[stop-pipeline]," << r.source_us << ',' << r.start_ns << ','
                << r.drain_end_ns << ',' << r.end_ns << ',' << r.remote_processing_ns
                << ',' << r.belief_processing_ns << ',' << r.input_count << ','
                << r.remote_count << ',' << r.belief_count << '\n';
        }
        for (std::size_t i = 0; i < belief_size; ++i) {
            const auto & r = beliefs[i];
            out << "[stop-belief]," << r.source_us << ',' << r.sample_us << ','
                << r.arrival.callback_ns << ',' << r.arrival.callback_wall_ns << ','
                << r.arrival.middleware_received_ns << ',' << r.enqueue_ns << ','
                << r.dispatch_ns << ',' << r.accepted_ns << ',' << r.accepted << '\n';
        }
        out << "[stop-pipeline-end]," << vehicle << ',' << pipeline_size << ','
            << belief_size << '\n';
        for (std::size_t i = 0; i < execution_count; ++i) {
            const auto & e = execution_checks[i];
            out << "[stop-execution-check]," << vehicle << ',' << e.frame << ',' << e.reason
                << ',' << e.aircraft << ',' << e.command_stamp << ',' << e.held_range
                << ",nan\n";  // Reserved column in the execution-check log format.
        }
        if (execution_count) out << "[stop-execution-check-end]," << vehicle << ','
            << execution_count << ',' << execution_dropped << '\n';
        for (std::size_t i = 0; i < clock_count; ++i) {
            const auto & r = clock_records[i];
            out << "[stop-evaluation-clock]," << vehicle << ',' << r.scheduled_us << ','
                << r.wall_us << ',' << r.reference_us << ',' << r.applied_us << ','
                << r.state_us << ',' << r.uncertainty_us << ',' << r.fault << ','
                << r.observed_only << '\n';
        }
        if (clock_count) out << "[stop-evaluation-clock-end]," << vehicle << ','
            << clock_count << ',' << clock_dropped << '\n';
        for (std::size_t i = 0; i < peer_clock_count; ++i) {
            const auto & r = peer_clocks[i];
            out << "[stop-peer-clock]," << vehicle << ',' << r.peer << ',' << r.decision_us
                << ',' << r.evaluation_ns << ',' << r.evaluation_wall_ns << ',' << r.belief_us
                << ',' << r.belief_enqueue_ns << ',' << r.peer_report_us << ',' << r.peer_nominal_us
                << ',' << r.peer_callback_ns << ',' << r.peer_callback_wall_ns << ',' << r.peer_state_us << '\n';
        }
        out << "[stop-peer-clock-end]," << vehicle << ',' << peer_clock_count << ','
            << peer_clock_dropped << '\n';
    }
};
}  // namespace collision_avoidance::selection
