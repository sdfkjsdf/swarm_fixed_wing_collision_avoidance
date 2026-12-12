#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/estimator_trajectory_belief.hpp>
#include <px4_msgs/msg/airspeed_validated.hpp>

#include <collision_avoidance/communication/TrajectoryIntentTransport.hpp>
#include <collision_avoidance/msg/maneuver_coordination.hpp>
#include <collision_avoidance/msg/return_coordination.hpp>
#include <collision_avoidance/msg/return_dependency.hpp>
#include <collision_avoidance/msg/return_permission.hpp>
#include <collision_avoidance/msg/paired_recovery.hpp>
#include <collision_avoidance/selection/ManeuverSelectionWorker.hpp>

namespace collision_avoidance::communication
{

class DistributedManeuverSelectionRuntime
{
public:
    using DecisionCallback =
        std::function<void(const selection::ManeuverSelectionDecision &)>;

    using PeerIntentCallback = std::function<void(int, const estimation::TrajectoryIntentPacket &)>;

    DistributedManeuverSelectionRuntime(
        rclcpp::Node & node,
        int vehicle_id,
        int total_agent_count,
        const selection::ManeuverSelectionWorkerParams & worker_params,
        DecisionCallback decision_callback, PeerIntentCallback peer_intent_callback = {});
    ~DistributedManeuverSelectionRuntime();

    DistributedManeuverSelectionRuntime(
        const DistributedManeuverSelectionRuntime &) = delete;
    DistributedManeuverSelectionRuntime & operator=(
        const DistributedManeuverSelectionRuntime &) = delete;

    bool enabled() const noexcept;
    // Exports stage + MASD/graph observations only after the executor stops.
    void stopAndWriteStageTiming(std::ostream & out);
    void setActivationEnabled(bool enabled) noexcept;
    bool pushPeerState(const formation::AlignedPeerState & sample) noexcept
    {
        return m_worker.pushPeerState(sample);
    }
    bool pushDcpaOdometry(const selection::DcpaOdometrySample & sample) noexcept
    {
        return m_worker.pushDcpaOdometry(sample);
    }
    bool pushNominalSetpoint(
        const selection::ManeuverSelectionNominalSetpointSnapshot & snapshot)
        noexcept;
    bool pushPublishedSetpoint(
        const selection::ManeuverSelectionPublishedSetpointSnapshot & snapshot)
        noexcept;

private:
    void onBelief(
        const px4_msgs::msg::EstimatorTrajectoryBelief & message,
        const rclcpp::MessageInfo & info);
    void onAirspeed(const px4_msgs::msg::AirspeedValidated & message);
    void drainWorkerOutput();

    rclcpp::Node & m_node;
    int m_vehicle_id{0};
    int m_total_agent_count{0};
    bool m_enabled{false};
    bool m_measure_pipeline{false};
    bool m_full_library_refresh{false};
    struct DecisionSendTiming { std::uint64_t stamp_us, steady_ns, wall_ns; };
    std::vector<DecisionSendTiming> m_decision_sends;
    std::size_t m_decision_send_drops{};
    DecisionCallback m_decision_callback;
    selection::ManeuverSelectionWorker m_worker;

    std::unique_ptr<TrajectoryIntentPublisher> m_intent_publisher;
    rclcpp::Publisher<
        collision_avoidance::msg::ManeuverCoordination>::SharedPtr
        m_decision_publisher;
    std::vector<std::unique_ptr<TrajectoryIntentSubscription>>
        m_intent_subscriptions;
    std::vector<rclcpp::Subscription<
        collision_avoidance::msg::ManeuverCoordination>::SharedPtr>
        m_decision_subscriptions;
    rclcpp::Subscription<px4_msgs::msg::EstimatorTrajectoryBelief>::SharedPtr
        m_belief_subscription;
    rclcpp::Subscription<px4_msgs::msg::AirspeedValidated>::SharedPtr
        m_airspeed_subscription;
    using PairedMessage = collision_avoidance::msg::PairedRecovery;
    rclcpp::Publisher<PairedMessage>::SharedPtr m_paired_publisher;
    std::vector<rclcpp::Subscription<PairedMessage>::SharedPtr> m_paired_subscriptions;
    using PermissionMessage = collision_avoidance::msg::ReturnPermission;
    rclcpp::Publisher<PermissionMessage>::SharedPtr m_permission_publisher;
    std::vector<rclcpp::Subscription<PermissionMessage>::SharedPtr> m_permission_subscriptions;
    using DependencyMessage = collision_avoidance::msg::ReturnDependency;
    rclcpp::Publisher<DependencyMessage>::SharedPtr m_dependency_publisher;
    std::vector<rclcpp::Subscription<DependencyMessage>::SharedPtr> m_dependency_subscriptions;
    using ReturnMessage = collision_avoidance::msg::ReturnCoordination;
    rclcpp::Publisher<ReturnMessage>::SharedPtr m_return_publisher;
    std::vector<rclcpp::Subscription<ReturnMessage>::SharedPtr> m_return_subscriptions;
    rclcpp::TimerBase::SharedPtr m_output_timer;
    rclcpp::Waitable::SharedPtr m_coordination_event;
};

}  // namespace collision_avoidance::communication
