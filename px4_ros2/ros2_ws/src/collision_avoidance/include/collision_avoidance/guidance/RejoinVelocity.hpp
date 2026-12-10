#pragma once

#include <collision_avoidance/common/GlobalTypes.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace collision_avoidance::guidance
{

// Project the nominal horizontal velocity onto the intersection of the
// speed annulus and peer closing-speed half-planes. The nearest feasible
// point is either on one boundary or at an intersection of two boundaries.
// This is a rejoin reference only. It never authorizes a safety override.
struct Velocity { double n, e; };
inline double dot(Velocity a, Velocity b) { return a.n*b.n + a.e*b.e; }
inline Velocity add(Velocity a, double k, Velocity b) { return {a.n+k*b.n, a.e+k*b.e}; }

enum class Projection { Unchanged, Projected, Infeasible };
inline Projection projectRejoin(const types::ControlSnapshot & snapshot, int id,
                         float spacing, float vmin, float vmax, Velocity & target)
{
    struct Limit { Velocity normal; double bound; };
    std::array<Limit,types::kMaxAgents> limits{};
    std::size_t count = 0;
    const auto & self = snapshot.agents[id];
    constexpr double horizon_s = 4.5; // same duration as the trajectory predictor
    constexpr double eps = 1.e-6;
    for (int j=0; j<snapshot.num_agents && j<static_cast<int>(types::kMaxAgents); ++j) {
        const auto & peer = snapshot.agents[j];
        if (j == id || !peer.update_state || !(std::abs(self.timestamp-peer.timestamp) <= .25)) continue;
        const double dn = peer.position[0]-self.position[0], de = peer.position[1]-self.position[1];
        const double range = std::hypot(dn,de);
        if (!std::isfinite(range) || range <= eps) continue;
        const Velocity n{dn/range,de/range};
        const double bound = dot(n,{peer.velocity[0],peer.velocity[1]}) + (range-spacing)/horizon_s;
        if (std::isfinite(bound) && bound < vmax) limits[count++] = {n,bound};
    }
    const auto feasible = [&](Velocity v) {
        for (std::size_t i=0; i<count; ++i)
            if (dot(v,limits[i].normal) > limits[i].bound+eps) return false;
        return true;
    };
    if (feasible(target)) return Projection::Unchanged;
    double cost = std::numeric_limits<double>::infinity();
    Velocity best{};
    const auto consider = [&](Velocity v) {
        const double speed = std::hypot(v.n,v.e);
        if (speed < vmin-eps || speed > vmax+eps || !feasible(v)) return;
        const auto delta = add(v,-1.,target);
        const double d = dot(delta,delta);
        if (d < cost) { cost = d; best = v; }
    };
    for (std::size_t i=0; i<count; ++i) {
        const auto [n,b] = limits[i];
        const Velocity foot{b*n.n,b*n.e}, tangent{-n.e,n.n};
        consider(add(target,b-dot(n,target),n));
        for (const double r : {vmin,vmax}) {
            if (std::abs(b)>r) continue;
            const double t = std::sqrt(std::max(0.,r*r-b*b));
            consider(add(foot,t,tangent));
            consider(add(foot,-t,tangent));
        }
        for (std::size_t j=0; j<i; ++j) {
            const auto [m,d] = limits[j];
            const double det = dot(m,tangent);
            if (std::abs(det)>eps) consider(add(foot,(d-dot(m,foot))/det,tangent));
        }
    }
    if (!std::isfinite(cost)) return Projection::Infeasible;
    target = best;
    return Projection::Projected;
}

// Flocking produces a lateral acceleration rather than a commanded course.
// Project its one-step horizontal reference, keeping height and roll limits.
inline Projection projectFlockingRejoin(const types::ControlSnapshot & snapshot, int id,
    float spacing, float dt, float vmin, float vmax, float lat_limit, types::FwSetpoint & out)
{
    if (out.is_fallback || !(dt > 0.F) || !std::isfinite(out.course)
        || !std::isfinite(out.airspeed) || !std::isfinite(out.height_rate)
        || !std::isfinite(out.lateral_acceleration)) return Projection::Unchanged;
    const auto horizontal = [&](float speed) {
        return std::sqrt(std::max(0.F, speed*speed-out.height_rate*out.height_rate));
    };
    const double course = out.course;
    const double speed = horizontal(out.airspeed);
    if (speed < 1.) return Projection::Unchanged;
    const double angle = course + dt*out.lateral_acceleration/speed;
    Velocity v{speed*std::cos(angle),speed*std::sin(angle)};
    const auto status = projectRejoin(snapshot,id,spacing,horizontal(vmin),horizontal(vmax),v);
    if (status == Projection::Projected) {
        const double delta = std::remainder(std::atan2(v.e,v.n)-course,2.*M_PI);
        out.airspeed = std::clamp(static_cast<float>(std::hypot(v.n,v.e,out.height_rate)),vmin,vmax);
        out.lateral_acceleration = std::clamp(static_cast<float>(speed*delta/dt),-lat_limit,lat_limit);
    }
    return status;
}
} // namespace collision_avoidance::guidance
