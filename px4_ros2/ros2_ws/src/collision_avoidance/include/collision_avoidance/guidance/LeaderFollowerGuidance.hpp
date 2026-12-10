#pragma once

#include <collision_avoidance/common/GlobalTypes.hpp>
#include <optional>
#include <cstdint>

namespace collision_avoidance::guidance
{
enum class OrbitPhase : std::uint8_t { Cruise, AcquireOrbit, CountLaps, Join, Hold, Aligned };

// Horizontal guidance for the reference five-aircraft layout. ID 0 leads,
// IDs 1/2 take the near/far right slots and IDs 3/4 the near/far left slots.
class LeaderFollowerGuidance
{
public:
    LeaderFollowerGuidance(float cruise, float speed_min, float speed_max,
                           float roll_limit_deg, float gravity);
    types::FwSetpoint compute(const types::ControlSnapshot & snapshot, int vehicle_id,
                              float height_reference, std::optional<OrbitPhase> phase = std::nullopt,
                              bool rejoining = false);
    struct Orbit {
        float north_m{300.F}, east_m{300.F}, radius_m{350.F};
        float cruise_before_join_s{8.F}, initial_course_rad{0.F};
        bool forward_route{false}, sweep{false};
        // Distance between adjacent positions on each arm of the formation.
        float slot_step_m{50.F};
        // The two clockwise circles share their easternmost point.
        static constexpr float approach_radius = 1250.F;
        void configureSweep(float entry_n, float entry_e);
    };
    enum class RouteStage { Waiting, Straight, SCurve, LargeOrbit, Ellipse };
    struct Route {
        float north{}, east{}, course{};
        static constexpr float straight_m = 1500.F, curve_m = 2200.F;
        static constexpr float bridge_m = 600.F, major_m = 780.F, minor_m = 560.F;
        static constexpr float amplitude_m = 160.F, radius_m = 650.F;
    };
    RouteStage routeStage() const { return route_stage_; }
    const Route & route() const { return route_; }
    void setOrbit(Orbit orbit);
    bool orbitEnabled() const { return orbit_.has_value(); }
    bool joining() const { return joining_; }
    struct RejoinStats { unsigned evaluated{}, projected{}, infeasible{}; };
    RejoinStats rejoinStats() const { return rejoin_stats_; }
    void reset();

private:
    RejoinStats rejoin_stats_{};
    float leaderCourseRate(double time, float course);
    RouteStage route_stage_{RouteStage::Waiting};
    Route route_{};
    float cruise_, speed_min_, speed_max_, roll_limit_rad_, gravity_;
    std::optional<Orbit> orbit_;
    std::optional<double> cruise_start_;
    bool joining_{}, inner_circle_{};
    std::optional<float> previous_ellipse_angle_;
    double ellipse_swept_{};
public:
    double ellipseTurns() const { return ellipse_swept_ / 6.283185307179586; }
private:
    double course_time_{};
    float previous_course_{}, course_rate_{};
};
// Leader-owned mission state, driven by measured flight in the common NED frame.
class ThreeLapMission
{
public:
    static constexpr double initial_cruise_s = 15.0;
    static constexpr unsigned required_laps = 3;
    explicit ThreeLapMission(LeaderFollowerGuidance::Orbit orbit) : orbit_(orbit) {}
    void update(const types::ControlSnapshot & snapshot, bool all_active = true);
    OrbitPhase phase() const { return phase_; }
    void reset() { *this = ThreeLapMission(orbit_); }
    unsigned completedLaps() const { return completed_laps_; }

private:
    LeaderFollowerGuidance::Orbit orbit_;
    OrbitPhase phase_{OrbitPhase::Cruise};
    unsigned completed_laps_{};
    std::optional<double> start_, previous_time_, previous_angle_, in_slot_since_;
    double angle_swept_{};
};
} // namespace collision_avoidance::guidance
