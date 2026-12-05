#include <collision_avoidance/guidance/LeaderFollowerGuidance.hpp>
#include <gtest/gtest.h>
#include <cmath>

using collision_avoidance::guidance::LeaderFollowerGuidance;
using collision_avoidance::types::ControlSnapshot;

namespace {
ControlSnapshot onStation(float course)
{
    ControlSnapshot snap;
    snap.num_agents = 5;
    for (int id = 0; id < 5; ++id) {
        auto & state = snap.agents[id];
        const float along = id == 0 ? 0.F : (id % 2 == 1 ? 50.F : 100.F) / std::sqrt(2.F);
        const float across = id <= 2 ? along : -along;
        state.position = {along*std::cos(course)-across*std::sin(course),
                          along*std::sin(course)+across*std::cos(course), -80.F};
        state.velocity = {20.F*std::cos(course),20.F*std::sin(course),0.F};
        state.update_state = true;
        state.timestamp = 2.0;
    }
    return snap;
}
}

TEST(LeaderFollower, RotatedSlotsGiveNominalSpeedAndZeroTurn)
{
    for (float course : {0.F, 1.5F, -2.9F}) {
        auto snap = onStation(course);
        for (int id = 0; id < 5; ++id) {
            LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
            const auto out = g.compute(snap, id, -80.F);
            EXPECT_FALSE(out.is_fallback);
            EXPECT_NEAR(out.lateral_acceleration, 0.F, 1.e-4F);
            EXPECT_NEAR(out.airspeed, 20.F, 1.e-4F);
        }
    }
}

TEST(LeaderFollower, FollowsAssignedSideAndBoundsSpeed)
{
    auto snap = onStation(0.F);
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    snap.agents[1].position = {-150.F,0.F,-80.F};
    snap.agents[3].position = snap.agents[1].position;
    EXPECT_GT(g.compute(snap,1,-80.F).lateral_acceleration, 0.F);
    EXPECT_LT(g.compute(snap,3,-80.F).lateral_acceleration, 0.F);
    EXPECT_FLOAT_EQ(g.compute(snap,1,-80.F).airspeed,25.F);
    snap.agents[1].position[0] = 200.F;
    EXPECT_FLOAT_EQ(g.compute(snap,1,-80.F).airspeed,12.F);
}

TEST(LeaderFollower, MissingLeaderFallsBackAndReacquiresWithoutTurnSpike)
{
    auto snap = onStation(3.13F);
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    EXPECT_FALSE(g.compute(snap,1,-80.F).is_fallback);
    auto next = onStation(-3.13F);
    next.agents[1].timestamp += 0.2;
    const auto turning = g.compute(next,1,-80.F);
    EXPECT_GT(turning.lateral_acceleration,0.F);
    EXPECT_LT(turning.lateral_acceleration,9.80665F*std::tan(50.F*0.017453293F));
    next.agents[0].update_state = false;
    EXPECT_TRUE(g.compute(next,1,-80.F).is_fallback);
    EXPECT_FALSE(g.compute(next,0,-80.F).is_fallback);
    next.agents[0].update_state = true;
    EXPECT_NEAR(g.compute(next,1,-80.F).lateral_acceleration,0.F,1.e-4F);
}

TEST(LeaderFollower, OrbitTurnsWithFieldAndRejectsInvalidRadius)
{
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    LeaderFollowerGuidance::Orbit orbit;
    orbit.radius_m = 0.F;
    EXPECT_THROW(g.setOrbit(orbit), std::invalid_argument);
    orbit.radius_m = 350.F;
    g.setOrbit(orbit);
    auto snap = onStation(0.F);
    auto & leader = snap.agents[0];
    leader.velocity = {0.F,20.F,0.F};
    leader.position = {650.F,300.F,-80.F};
    const float steady = 400.F/350.F;
    EXPECT_NEAR(g.compute(snap,0,-80.F).lateral_acceleration, steady, 1.e-4F);
    leader.position[0] += 35.F;
    EXPECT_GT(g.compute(snap,0,-80.F).lateral_acceleration, steady);
    leader.position[0] -= 70.F;
    EXPECT_LT(g.compute(snap,0,-80.F).lateral_acceleration, steady);
    leader.position[0] = 300.F;
    EXPECT_FLOAT_EQ(g.compute(snap,0,-80.F).lateral_acceleration, 0.F);
}

TEST(LeaderFollower, CruiseThenRearSlotIndependentOfLeaderDropout)
{
    for (int id=1; id<=4; ++id) {
        LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
        g.setOrbit({});
        auto snap = onStation(0.F);
        auto & self = snap.agents[id];
        self.position[0] *= -1.F;
        snap.agents[0].update_state = false;
        EXPECT_FALSE(g.compute(snap,id,-80.F).is_fallback);
        self.timestamp += 7.99;
        EXPECT_FALSE(g.compute(snap,id,-80.F).is_fallback);
        EXPECT_FALSE(g.joining());
        self.timestamp += 0.02;
        EXPECT_TRUE(g.compute(snap,id,-80.F).is_fallback);
        EXPECT_TRUE(g.joining());
        snap.agents[0].update_state = true;
        auto out = g.compute(snap,id,-80.F);
        EXPECT_FALSE(out.is_fallback);
        EXPECT_NEAR(out.airspeed,20.F,1.e-4F);
        EXPECT_NEAR(out.lateral_acceleration,0.F,1.e-4F);
        g.reset();
        g.compute(snap,id,-80.F);
        EXPECT_FALSE(g.joining());
    }
}

TEST(LeaderFollower, TracksVelocityOfRearSlotsAroundCircularTurn)
{
    const float rate = 20.F/350.F;
    for (int id=1; id<=4; ++id) {
        LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
        LeaderFollowerGuidance::Orbit orbit;
        orbit.cruise_before_join_s = 0.F;
        g.setOrbit(orbit);
        auto snap = onStation(0.F);
        g.compute(snap,id,-80.F);
        const float course = 0.2F*rate;
        const float c = std::cos(course), s = std::sin(course);
        const float step = (id%2 == 1 ? 50.F : 100.F)/std::sqrt(2.F);
        const float rear = -step, right = id<=2 ? step : -step;
        const float vf = 20.F-rate*right, vr = rate*rear;
        snap.agents[0].velocity = {20.F*c,20.F*s,0.F};
        auto & self = snap.agents[id];
        self.position = {rear*c-right*s,rear*s+right*c,-80.F};
        self.velocity = {vf*c-vr*s,vf*s+vr*c,0.F};
        self.timestamp += 0.2;
        const auto out = g.compute(snap,id,-80.F);
        const float slot_speed = std::hypot(vf,vr);
        EXPECT_NEAR(out.airspeed,slot_speed,1.e-3F);
        EXPECT_NEAR(out.lateral_acceleration,slot_speed*rate,1.e-3F);
    }
}
