#pragma once

#include <collision_avoidance/common/GlobalTypes.hpp>
#include <optional>

namespace collision_avoidance::guidance
{
// Horizontal guidance for the reference five-aircraft layout. ID 0 leads,
// IDs 1/2 take the near/far right slots and IDs 3/4 the near/far left slots.
class LeaderFollowerGuidance
{
public:
    LeaderFollowerGuidance(float cruise, float speed_min, float speed_max,
                           float roll_limit_deg, float gravity);
    types::FwSetpoint compute(const types::ControlSnapshot & snapshot, int vehicle_id,
                              float height_reference);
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
} // namespace collision_avoidance::guidance
