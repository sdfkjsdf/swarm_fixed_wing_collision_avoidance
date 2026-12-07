#pragma once

#include <collision_avoidance/common/GlobalTypes.hpp>
#include <optional>
#include <cstdint>

namespace collision_avoidance::guidance
{
enum class OrbitPhase : std::uint8_t { Cruise, AcquireOrbit, CountLaps, Join, Hold };

// Horizontal guidance for the reference five-aircraft layout. ID 0 leads,
// IDs 1/2 take the near/far right slots and IDs 3/4 the near/far left slots.
class LeaderFollowerGuidance
{
public:
    LeaderFollowerGuidance(float cruise, float speed_min, float speed_max,
                           float roll_limit_deg, float gravity);
    types::FwSetpoint compute(const types::ControlSnapshot & snapshot, int vehicle_id,
                              float height_reference, std::optional<OrbitPhase> phase = std::nullopt);
    struct Orbit {
        float north_m{300.F}, east_m{300.F}, radius_m{350.F};
        float cruise_before_join_s{8.F}, initial_course_rad{0.F};
    };
    void setOrbit(Orbit orbit);
    bool orbitEnabled() const { return orbit_.has_value(); }
    bool joining() const { return joining_; }
    void reset();

private:
    float leaderCourseRate(double time, float course);
    float cruise_, speed_min_, speed_max_, roll_limit_rad_, gravity_;
    std::optional<Orbit> orbit_;
    std::optional<double> cruise_start_;
    bool joining_{};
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
    void update(const types::ControlSnapshot & snapshot);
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
