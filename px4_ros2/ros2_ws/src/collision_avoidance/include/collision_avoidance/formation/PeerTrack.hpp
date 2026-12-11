#pragma once

#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryIntent.hpp>

namespace collision_avoidance::formation
{
// Kinematics already aligned by the formation tracker. Keep the original
// cooperative report stamp separate from the instant of the corrected state.
struct AlignedPeerState {
    int vehicle_id{-1};
    std::uint64_t source_us{}, epoch{}, aligned_us{};
    estimation::PredictInput held{};
    estimation::PredictState state{};
};

// Wadley et al. (2013), Track Manager, pp. 5–6. Times are synchronized source
// sample times in microseconds. A track is owned by the ROS executor.
class PeerTrack {
public:
    enum class Model { Unavailable, Velocity, Acceleration, Turn, ExecutionInput, SharedTrajectory };
    std::uint64_t odometryTime() const { return latest_.time; }
    bool hasExecutionAfterOdometryAt(std::uint64_t time) const;
    void observeOdometry(std::uint64_t time, const estimation::PoseVel & motion, std::uint8_t reset);
    void observeIntent(const estimation::TrajectoryIntentPacket & packet);
    Model at(std::uint64_t time, const estimation::TrajectoryPredict & predictor,
             estimation::PoseVel & motion, AlignedPeerState * aligned = nullptr, std::uint64_t * source_us = nullptr);
    static constexpr std::uint64_t lifetime_us = 3'000'000;

private:
    struct Observation {
        std::uint64_t time{};
        estimation::PoseVel motion{};
        Eigen::Vector3f acceleration{Eigen::Vector3f::Zero()};
        bool has_acceleration{};
    };
    Observation latest_{}, velocity_reference_{};
    // Retain causal anchors when several translated PX4 stamps lead the frame.
    std::array<Observation, 64> history_{};
    std::size_t head_{};
    std::uint8_t reset_{};
    std::uint64_t intent_time_{}, intent_epoch_{}, reset_time_{};
    estimation::PredictState source_{};
    estimation::PredictInput command_{};
    estimation::ReconstructTrajectory path_{};
    bool has_command_{}, has_path_{};

    static Model propagateObservation(const Observation & observation, double dt,
                                      estimation::PoseVel & result);
};
} // namespace collision_avoidance::formation
