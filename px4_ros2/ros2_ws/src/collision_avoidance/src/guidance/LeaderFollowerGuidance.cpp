#include <collision_avoidance/guidance/LeaderFollowerGuidance.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace collision_avoidance::guidance
{
namespace
{
constexpr float radians = 0.01745329252F;
constexpr float lookahead_m = 30.0F;
constexpr float slot_step_m = 50.0F;
constexpr float lateral_rate_gain_s = 3.33F;
constexpr float along_track_gain = 0.1F;
constexpr float field_gain = 3.F;
constexpr float heading_gain = 0.65F;
constexpr float slot_gain = 0.20F;
float turnAcceleration(float speed, float course, float desired, float turn_rate, float limit)
{
    const float error = std::remainder(desired - course, 2.F * static_cast<float>(M_PI));
    return std::clamp(speed * (turn_rate + heading_gain * error), -limit, limit);
}
}

LeaderFollowerGuidance::LeaderFollowerGuidance(float cruise, float speed_min, float speed_max,
                                               float roll_limit_deg, float gravity)
: cruise_(cruise), speed_min_(speed_min), speed_max_(speed_max),
  roll_limit_rad_(roll_limit_deg * radians), gravity_(gravity)
{}

void LeaderFollowerGuidance::setOrbit(Orbit orbit)
{
    if (!std::isfinite(orbit.north_m) || !std::isfinite(orbit.east_m)
        || !std::isfinite(orbit.radius_m) || orbit.radius_m <= 0.F
        || !std::isfinite(orbit.cruise_before_join_s) || orbit.cruise_before_join_s < 0.F
        || !std::isfinite(orbit.initial_course_rad)) {
        throw std::invalid_argument("Invalid leader-follower orbit");
    }
    orbit_ = orbit;
    reset();
}

void LeaderFollowerGuidance::reset()
{
    cruise_start_.reset();
    joining_ = false;
    course_time_ = 0.0;
    course_rate_ = 0.0F;
}

float LeaderFollowerGuidance::leaderCourseRate(double time, float course)
{
    // The peer snapshot carries earth-frame velocity. Differentiate its unwrapped
    // ground track over distinct aligned sample times, not ROS callback intervals.
    const double dt = time - course_time_;
    if (course_time_ == 0.0 || dt < 0.0 || dt > 0.5) {
        course_rate_ = 0.0F;
    } else if (dt < 0.1) {
        return course_rate_;
    } else {
        course_rate_ = std::remainder(course - previous_course_, 2.0F * static_cast<float>(M_PI))
            / static_cast<float>(dt);
    }
    previous_course_ = course;
    course_time_ = time;
    return course_rate_;
}

types::FwSetpoint LeaderFollowerGuidance::compute(const types::ControlSnapshot & snapshot,
                                                   int vehicle_id, float height_reference)
{
    types::FwSetpoint out;
    out.height_setpoint = height_reference;
    out.airspeed = std::clamp(cruise_, speed_min_, speed_max_);
    if (vehicle_id < 0 || vehicle_id >= snapshot.num_agents || vehicle_id > 4) return out;
    const auto & self = snapshot.agents[vehicle_id];
    const float speed = std::hypot(self.velocity[0], self.velocity[1]);
    if (!std::isfinite(speed) || speed < 1.0F) return out;
    out.course = std::atan2(self.velocity[1], self.velocity[0]);
    const float turn_limit = gravity_ * std::tan(roll_limit_rad_);
    if (orbit_ && vehicle_id == 0) {
        const float dn = self.position[0] - orbit_->north_m;
        const float de = self.position[1] - orbit_->east_m;
        const float radius = std::hypot(dn,de);
        if (!std::isfinite(radius)) return out;
        if (radius >= 1.F) {
            const float radial_n = dn / radius, radial_e = de / radius;
            const float correction = field_gain * (radius / orbit_->radius_m - 1.F);
            const float desired = std::atan2(radial_n - correction*radial_e,
                                              -radial_e - correction*radial_n);
            const float radial_speed = radial_n*self.velocity[0] + radial_e*self.velocity[1];
            const float bearing_rate = (radial_n*self.velocity[1] - radial_e*self.velocity[0]) / radius;
            const float field_rate = bearing_rate + field_gain*radial_speed
                / (orbit_->radius_m * (1.F + correction*correction));
            out.lateral_acceleration = turnAcceleration(speed, out.course, desired, field_rate, turn_limit);
        }
        out.is_fallback = false;
        return out;
    }
    if (orbit_ && vehicle_id > 0) {
        if (!std::isfinite(self.timestamp)) return out;
        if (!cruise_start_ || self.timestamp < *cruise_start_) cruise_start_ = self.timestamp;
        joining_ = self.timestamp - *cruise_start_ >= orbit_->cruise_before_join_s;
        if (!joining_) {
            out.lateral_acceleration = turnAcceleration(speed, out.course, orbit_->initial_course_rad,
                                                        0.F, turn_limit);
            out.is_fallback = false;
            return out;
        }
    }
    if (vehicle_id == 0) {
        out.is_fallback = false;
        return out;
    }

    const auto & leader = snapshot.agents[0];
    const float leader_speed = std::hypot(leader.velocity[0], leader.velocity[1]);
    if (!leader.update_state || !std::isfinite(leader_speed) || leader_speed < 1.0F) {
        course_time_ = 0.0;
        course_rate_ = 0.F;
        return out;
    }
    const float north = self.position[0] - leader.position[0];
    const float east = self.position[1] - leader.position[1];
    if (!std::isfinite(north) || !std::isfinite(east)) return out;
    const float c = leader.velocity[0] / leader_speed;
    const float s = leader.velocity[1] / leader_speed;
    const float course = std::atan2(s,c);
    const float along = c*north + s*east;
    const float across = -s*north + c*east;
    const float side = vehicle_id <= 2 ? 1.0F : -1.0F;
    const float distance = vehicle_id % 2 == 1 ? slot_step_m : 2.0F*slot_step_m;
    const float slot_forward = distance * std::cos(45.0F*radians);
    if (orbit_) {
        // Differentiate the rear slot in the rotating leader track frame.
        const float rear = -slot_forward, right = side*slot_forward;
        const float rate = std::clamp(leaderCourseRate(self.timestamp, course),
                                      -turn_limit/leader_speed, turn_limit/leader_speed);
        const float forward_velocity = leader_speed - rate*right + slot_gain*(rear - along);
        const float right_velocity = rate*rear + slot_gain*(right - across);
        const float desired = course + std::atan2(right_velocity, forward_velocity);
        out.airspeed = std::clamp(std::hypot(forward_velocity, right_velocity), speed_min_, speed_max_);
        out.lateral_acceleration = turnAcceleration(speed, out.course, desired, rate, turn_limit);
        out.is_fallback = false;
        return out;
    }
    const float dx = slot_forward - along;
    const float dy = side * slot_forward - across;
    const float dv_n = self.velocity[0] - leader.velocity[0];
    const float dv_e = self.velocity[1] - leader.velocity[1];
    const float dy_rate = leaderCourseRate(self.timestamp, course)*along - (-s*dv_n + c*dv_e);
    const float weight = 0.5F * (1.0F - std::tanh(5.0F * (std::hypot(dx,dy) - lookahead_m)));
    const float los = std::atan2(dy + lateral_rate_gain_s*dy_rate, dx + 2.0F*lookahead_m*weight);
    const float lateral = 2.0F*speed*speed*std::sin(los + course - out.course) / lookahead_m;
    const float bank = roll_limit_rad_*std::tanh(std::atan(lateral/gravity_) / roll_limit_rad_);
    out.lateral_acceleration = gravity_ * std::tan(bank);
    // PX4 accepts a speed target; its longitudinal loop tracks the reference
    // that the original model passes to its own longitudinal acceleration loop.
    out.airspeed = std::clamp(leader_speed + along_track_gain*dx, speed_min_, speed_max_);
    out.is_fallback = false;
    return out;
}
} // namespace collision_avoidance::guidance
