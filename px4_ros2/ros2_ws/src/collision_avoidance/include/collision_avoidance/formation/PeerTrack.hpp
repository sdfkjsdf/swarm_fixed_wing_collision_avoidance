#pragma once

#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryIntent.hpp>

namespace collision_avoidance::formation
{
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
             estimation::PoseVel & motion);
    static constexpr std::uint64_t lifetime_us = 3'000'000;

private:
    struct Observation {
        std::uint64_t time{};
        estimation::PoseVel motion{};
        Eigen::Vector3f acceleration{Eigen::Vector3f::Zero()};
        bool has_acceleration{};
    };
    Observation latest_{}, previous_{}, velocity_reference_{};
    std::uint8_t reset_{};
    std::uint64_t intent_time_{}, reset_time_{};
    estimation::PredictState source_{};
    estimation::PredictInput command_{};
    estimation::ReconstructTrajectory path_{};
    bool has_command_{}, has_path_{};

    static Model propagateObservation(const Observation & observation, double dt,
                                      estimation::PoseVel & result);
};
} // namespace collision_avoidance::formation
