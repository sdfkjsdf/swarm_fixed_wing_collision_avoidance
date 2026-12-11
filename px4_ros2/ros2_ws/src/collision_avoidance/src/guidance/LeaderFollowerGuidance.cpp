#include <collision_avoidance/guidance/LeaderFollowerGuidance.hpp>

#include <algorithm>
#include <collision_avoidance/guidance/RejoinVelocity.hpp>
#include <cmath>
#include <stdexcept>

namespace collision_avoidance::guidance
{
namespace
{

constexpr float radians = 0.01745329252F;
constexpr float lookahead_m = 30.0F;
constexpr float lateral_rate_gain_s = 3.33F;
constexpr float along_track_gain = 0.1F;
constexpr float field_gain = 3.F;
constexpr float heading_gain = 0.65F;
constexpr float slot_gain = 0.20F;
float slotComponent(int id, float slot_step_m)
{
    return (id % 2 == 1 ? slot_step_m : 2.F*slot_step_m) * std::cos(45.F*radians);
}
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

void LeaderFollowerGuidance::Orbit::configureSweep(float entry_n, float entry_e)
{
    sweep = forward_route = true;
    radius_m = 520.F;
    north_m = entry_n - approach_radius * std::sin(initial_course_rad);
    east_m = entry_e + approach_radius * std::cos(initial_course_rad) + approach_radius - radius_m;
}

void LeaderFollowerGuidance::setOrbit(Orbit orbit)
{
    if (!std::isfinite(orbit.north_m) || !std::isfinite(orbit.east_m)
        || !std::isfinite(orbit.radius_m) || orbit.radius_m <= 0.F
        || !std::isfinite(orbit.cruise_before_join_s) || orbit.cruise_before_join_s < 0.F
        || !std::isfinite(orbit.slot_step_m) || orbit.slot_step_m <= 0.F
        || !std::isfinite(orbit.initial_course_rad)) {
        throw std::invalid_argument("Invalid leader-follower orbit");
    }
    orbit_ = orbit;
    reset();
}

void LeaderFollowerGuidance::reset()
{
    rejoin_stats_ = {};
    route_stage_ = RouteStage::Waiting;
    inner_circle_ = false;
    previous_ellipse_angle_.reset();
    ellipse_swept_ = 0.;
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
                                                   int vehicle_id, float height_reference,
                                                   std::optional<OrbitPhase> phase, bool rejoining)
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
    if (phase && orbit_ && (*phase == OrbitPhase::Cruise || (vehicle_id > 0 && *phase < OrbitPhase::Join))) {
        joining_ = false;
        out.lateral_acceleration = turnAcceleration(speed, out.course, orbit_->initial_course_rad, 0.F, turn_limit);
        out.is_fallback = false;
        return out;
    }
    if (orbit_ && vehicle_id == 0) {
        float center_n = orbit_->north_m, center_e = orbit_->east_m;
        float target_radius = orbit_->radius_m;
        if (orbit_->sweep && phase != OrbitPhase::Hold) {
            // Hand over at the common southbound tangent, never on later laps.
            if (self.position[0] <= center_n && self.position[1] > center_e)
                inner_circle_ = true;
            if (!inner_circle_) {
                center_e -= Orbit::approach_radius - target_radius;
                target_radius = Orbit::approach_radius;
            }
        }
        if (orbit_->forward_route && phase == OrbitPhase::Hold) {
            if (route_stage_ == RouteStage::Waiting) {
                route_ = {self.position[0], self.position[1],
                          orbit_->sweep ? static_cast<float>(M_PI_2) : out.course};
                route_stage_ = RouteStage::Straight;
            }
            const float c = std::cos(route_.course), s = std::sin(route_.course);
            const float n = self.position[0] - route_.north, e = self.position[1] - route_.east;
            const float along = c*n + s*e, across = -s*n + c*e;
            if (route_stage_ == RouteStage::Straight && along >= Route::straight_m) {
                route_stage_ = RouteStage::SCurve;
            }
            const float end = Route::straight_m + Route::curve_m;
            const float entry = end + (orbit_->sweep ? Route::bridge_m : 0.F);
            if (route_stage_ == RouteStage::SCurve && along >= entry) {
                route_stage_ = orbit_->sweep ? RouteStage::Ellipse : RouteStage::LargeOrbit;
            }
            if (route_stage_ == RouteStage::Ellipse) {
                // Circular vector field in normalized ellipse coordinates. Map
                // its tangent and derivative back before computing course rate.
                constexpr float a = Route::major_m, b = Route::minor_m;
                const float x = (along-entry)/a, y = (across-b)/b;
                const float dx = (c*self.velocity[0]+s*self.velocity[1])/a;
                const float dy = (-s*self.velocity[0]+c*self.velocity[1])/b;
                const float r = std::hypot(x,y);
                if (!(r > .001F)) return out;
                const float k = field_gain*(r-1.F), dk = field_gain*(x*dx+y*dy)/r;
                const float u = a*(-y-k*x), v = b*(x-k*y);
                const float du = a*(-dy-dk*x-k*dx), dv = b*(dx-dk*y-k*dy);
                const float rate = (u*dv-v*du)/(u*u+v*v);
                out.lateral_acceleration = turnAcceleration(speed,out.course,
                    route_.course+std::atan2(v,u),rate,turn_limit);
                const float angle = std::atan2(x,-y);
                if (previous_ellipse_angle_)
                    ellipse_swept_ += std::remainder(angle-*previous_ellipse_angle_,2.*M_PI);
                previous_ellipse_angle_ = angle;
                out.is_fallback = false;
                return out;
            }
            if (route_stage_ != RouteStage::LargeOrbit) {
                // Parametric S centreline with zero slope and curvature at both joins.
                const float k = 2.F * static_cast<float>(M_PI) / Route::curve_m;
                const float u = k * std::clamp(along - Route::straight_m, 0.F, Route::curve_m);
                const float amplitude = orbit_->sweep ? -Route::amplitude_m : Route::amplitude_m;
                const float y = amplitude * (.5F*std::sin(u) - .25F*std::sin(2.F*u));
                const float slope = .5F*amplitude*k*(std::cos(u) - std::cos(2.F*u));
                const float second = amplitude*k*k*(std::sin(2.F*u) - .5F*std::sin(u));
                constexpr float capture_m = 90.F;
                const float field = slope - (across - y)/capture_m;
                const float va = c*self.velocity[0] + s*self.velocity[1];
                const float vb = -s*self.velocity[0] + c*self.velocity[1];
                const float field_rate = (second*va + (slope*va-vb)/capture_m)/(1.F+field*field);
                out.lateral_acceleration = turnAcceleration(speed, out.course,
                    route_.course + std::atan(field), field_rate, turn_limit);
                out.is_fallback = false;
                return out;
            }
            target_radius = Route::radius_m;
            center_n = route_.north + end*c - target_radius*s;
            center_e = route_.east + end*s + target_radius*c;
        }
        const float dn = self.position[0] - center_n;
        const float de = self.position[1] - center_e;
        const float radius = std::hypot(dn,de);
        if (!std::isfinite(radius)) return out;
        if (radius >= 1.F) {
            const float radial_n = dn / radius, radial_e = de / radius;
            const float correction = field_gain * (radius / target_radius - 1.F);
            const float desired = std::atan2(radial_n - correction*radial_e,
                                              -radial_e - correction*radial_n);
            const float radial_speed = radial_n*self.velocity[0] + radial_e*self.velocity[1];
            const float bearing_rate = (radial_n*self.velocity[1] - radial_e*self.velocity[0]) / radius;
            const float field_rate = bearing_rate + field_gain*radial_speed
                / (target_radius * (1.F + correction*correction));
            out.lateral_acceleration = turnAcceleration(speed, out.course, desired, field_rate, turn_limit);
        }
        out.is_fallback = false;
        return out;
    }
    if (orbit_ && vehicle_id > 0) {
        if (!std::isfinite(self.timestamp)) return out;
        if (!cruise_start_ || self.timestamp < *cruise_start_) cruise_start_ = self.timestamp;
        joining_ = phase.has_value() || self.timestamp - *cruise_start_ >= orbit_->cruise_before_join_s;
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
    const float slot_forward = slotComponent(vehicle_id, orbit_ ? orbit_->slot_step_m : 50.F);
    if (orbit_) {
        // Differentiate the assigned slot in the rotating leader track frame.
        const float longitudinal = orbit_->forward_route ? slot_forward : -slot_forward;
        const float right = side*slot_forward;
        const float rate = std::clamp(leaderCourseRate(self.timestamp, course),
                                      -turn_limit/leader_speed, turn_limit/leader_speed);
        float gain = slot_gain;
        if (orbit_->sweep) {
            // Bound the correction relative to the moving slot. A kilometre
            // of lateral error must not demand an immediate right-angle turn.
            const float error = std::hypot(longitudinal-along, right-across);
            const float elapsed = static_cast<float>(self.timestamp-*cruise_start_);
            const float limit = 10.F * std::clamp(elapsed/50.F,0.F,1.F);
            gain = std::min({gain,limit/std::max(error,.01F),.004F+.196F*std::clamp((elapsed-70.F)/85.F,0.F,1.F)});
        }
        const float forward_velocity = leader_speed - rate*right + gain*(longitudinal - along);
        const float right_velocity = rate*longitudinal + gain*(right - across);
        float desired = course + std::atan2(right_velocity, forward_velocity);
        out.airspeed = std::clamp(std::hypot(forward_velocity, right_velocity), speed_min_, speed_max_);
        if (rejoining && orbit_->sweep && (phase == OrbitPhase::Join || phase == OrbitPhase::Aligned)) {
            Velocity target{out.airspeed*std::cos(desired), out.airspeed*std::sin(desired)};
            ++rejoin_stats_.evaluated;
            const auto status = projectRejoin(snapshot,vehicle_id,orbit_->slot_step_m,
                                              speed_min_,speed_max_,target);
            if (status == Projection::Projected) {
                ++rejoin_stats_.projected;
                desired = static_cast<float>(std::atan2(target.e,target.n));
                out.airspeed = std::clamp(static_cast<float>(std::hypot(target.n,target.e)),
                                          speed_min_,speed_max_);
            } else if (status == Projection::Infeasible) {
                // Retain the bounded leader-follower command. AMAC still has priority.
                ++rejoin_stats_.infeasible;
            }
        }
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
void ThreeLapMission::update(const types::ControlSnapshot & snapshot, bool all_active)
{
    if (snapshot.num_agents != 5 || phase_ == OrbitPhase::Hold) return;
    const auto & leader = snapshot.agents[0];
    const double now = leader.timestamp;
    if (!std::isfinite(now) || (previous_time_ && now <= *previous_time_)) return;
    const bool gap = previous_time_ && now - *previous_time_ > 1.0;
    previous_time_ = now;
    if (!start_) start_ = now;
    if (phase_ == OrbitPhase::Cruise) {
        if (now - *start_ < initial_cruise_s) return;
        if (orbit_.sweep) {
            const float entry_n = orbit_.north_m + orbit_.approach_radius*std::sin(orbit_.initial_course_rad);
            const float entry_e = orbit_.east_m + orbit_.radius_m - orbit_.approach_radius*(1.F+std::cos(orbit_.initial_course_rad));
            const float advance = (leader.position[0]-entry_n)*std::cos(orbit_.initial_course_rad)
                                + (leader.position[1]-entry_e)*std::sin(orbit_.initial_course_rad);
            if (!all_active || !(advance >= 0.F)) return;
            phase_ = OrbitPhase::Join;
        } else {
            phase_ = OrbitPhase::AcquireOrbit;
        }
    }
    const float vn = leader.velocity[0], ve = leader.velocity[1];
    const float speed = std::hypot(vn,ve);
    const float north = leader.position[0], east = leader.position[1];
    if (phase_ == OrbitPhase::Join || phase_ == OrbitPhase::Aligned) {
        bool all_in_slot = std::isfinite(speed) && speed > 1.F;
        for (int id = 1; all_in_slot && id < snapshot.num_agents; ++id) {
            const auto & peer = snapshot.agents[id];
            const float component = slotComponent(id, orbit_.slot_step_m);
            const float longitudinal = (orbit_.forward_route ? 1.F : -1.F)*component;
            const float right = (id <= 2 ? 1.F : -1.F)*component;
            const float target_n = north + (longitudinal*vn-right*ve)/speed;
            const float target_e = east + (longitudinal*ve+right*vn)/speed;
            all_in_slot = peer.update_state && std::abs(now-peer.sourceTime()) <= .25
                && std::hypot(peer.position[0]-target_n,peer.position[1]-target_e) <= (orbit_.sweep ? 8.F : 10.F);
            if (orbit_.sweep) {
                // Compare with the rotating slot velocity, including the
                // different speeds required on the inner and outer tracks.
                const float omega = speed / orbit_.radius_m;
                const float v_n = vn - omega*(target_e-east);
                const float v_e = ve + omega*(target_n-north);
                all_in_slot = all_in_slot && std::hypot(peer.velocity[0]-v_n,peer.velocity[1]-v_e) <= 2.F;
            }
        }
        if (orbit_.sweep) {
            const float dn = north-orbit_.north_m, de = east-orbit_.east_m;
            all_in_slot = all_in_slot && all_active && std::abs(std::hypot(dn,de)-orbit_.radius_m) <= 15.F
                && dn*ve-de*vn > .98F*orbit_.radius_m*speed;
        }
        if (gap || !all_in_slot) {
            in_slot_since_.reset();
            phase_ = OrbitPhase::Join;
        }
        if (all_in_slot) {
            if (!in_slot_since_) in_slot_since_ = now;
            if (now - *in_slot_since_ >= 10.0) {
                phase_ = OrbitPhase::Hold;
                if (orbit_.sweep) {
                    // Leave only through the north tangent, travelling east.
                    if (!(north > orbit_.north_m && std::abs(east-orbit_.east_m) <= 2.F
                          && ve > .999F*speed)) phase_ = OrbitPhase::Aligned;
                }
            }
        }
        return;
    }
    const double dn = north - orbit_.north_m, de = east - orbit_.east_m;
    const double radius = std::hypot(dn,de);
    const double error = std::abs(radius - orbit_.radius_m);
    if (gap || !std::isfinite(radius) || error > 20.0) {
        previous_angle_.reset();
        angle_swept_ = 0.0;
        phase_ = OrbitPhase::AcquireOrbit;
    }
    if (phase_ == OrbitPhase::AcquireOrbit) {
        // Require entry near the prescribed circle and a clockwise ground track.
        if (!(error <= 10.0 && speed > 1.F && dn*ve-de*vn > .9*radius*speed)) return;
        phase_ = OrbitPhase::CountLaps;
    }
    const double angle = std::atan2(de,dn);
    if (previous_angle_) angle_swept_ += std::remainder(angle - *previous_angle_,2.0*M_PI);
    previous_angle_ = angle;
    if (angle_swept_ >= 2.0*M_PI) {
        angle_swept_ -= 2.0*M_PI;
        if (++completed_laps_ == required_laps) phase_ = OrbitPhase::Join;
    }
}
} // namespace collision_avoidance::guidance
