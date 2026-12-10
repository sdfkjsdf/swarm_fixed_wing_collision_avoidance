#include <collision_avoidance/guidance/RejoinVelocity.hpp>
#include <collision_avoidance/guidance/LeaderFollowerGuidance.hpp>
#include <gtest/gtest.h>
#include <cmath>

using collision_avoidance::guidance::LeaderFollowerGuidance;
using collision_avoidance::types::ControlSnapshot;

namespace {
ControlSnapshot onStation(float course, float step_m = 50.F)
{
    ControlSnapshot snap;
    snap.num_agents = 5;
    for (int id = 0; id < 5; ++id) {
        auto & state = snap.agents[id];
        const float along = id == 0 ? 0.F : (id % 2 == 1 ? step_m : 2.F*step_m) / std::sqrt(2.F);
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

TEST(LeaderFollower, FollowersWaitForLeaderPermissionAndKeepSameSlotsInHold)
{
    using collision_avoidance::guidance::OrbitPhase;
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    g.setOrbit({});
    auto snap = onStation(0.F);
    snap.agents[1].position[0] = -300.F;
    for (auto phase : {OrbitPhase::Cruise,OrbitPhase::AcquireOrbit,OrbitPhase::CountLaps}) {
        snap.agents[1].timestamp += 400.;
        const auto cruise = g.compute(snap,1,-80.F,phase);
        EXPECT_FALSE(g.joining());
        EXPECT_FLOAT_EQ(cruise.airspeed,20.F);
        EXPECT_FLOAT_EQ(cruise.lateral_acceleration,0.F);
    }
    const auto join = g.compute(snap,1,-80.F,OrbitPhase::Join);
    ASSERT_TRUE(g.joining());
    const auto hold = g.compute(snap,1,-80.F,OrbitPhase::Hold);
    EXPECT_FLOAT_EQ(join.airspeed,25.F);
    EXPECT_FLOAT_EQ(join.airspeed,hold.airspeed);
    EXPECT_FLOAT_EQ(join.lateral_acceleration,hold.lateral_acceleration);
}

TEST(LeaderFollower, ThreeMeasuredClockwiseLapsThenAllFourSlotsForTenSeconds)
{
    using collision_avoidance::guidance::OrbitPhase;
    collision_avoidance::guidance::ThreeLapMission mission({});
    auto snap = onStation(0.F);
    auto & own = snap.agents[0];
    double t=0.;
    auto step = [&](int degree,float radius=350.F) {
        const double angle = degree*M_PI/180.;
        own.position = {300.F+radius*static_cast<float>(std::cos(angle)),
                        300.F+radius*static_cast<float>(std::sin(angle)),-80.F};
        own.velocity = {-20.F*static_cast<float>(std::sin(angle)),20.F*static_cast<float>(std::cos(angle)),0.F};
        own.timestamp = t;
        mission.update(snap);
        t+=0.25;
    };
    for (int i=0;i<60;++i) step(0);
    EXPECT_EQ(mission.phase(),OrbitPhase::Cruise);
    step(0,280.F);
    EXPECT_EQ(mission.phase(),OrbitPhase::AcquireOrbit);
    for (int i=0;i<=200;++i) step(i);
    step(201,390.F); // Incomplete off-orbit arcs do not count.
    for (int i=0;i<=300;++i) step(i);
    t+=3.; // An unobserved arc cannot complete a lap.
    for (int i=0;i<=100;++i) step(i);
    for (int i=99;i>=0;--i) step(i); // Subtract the retraced arc.
    EXPECT_EQ(mission.completedLaps(),0U);
    for (int i=1;i<=1079;++i) step(i);
    EXPECT_EQ(mission.completedLaps(),2U);
    EXPECT_EQ(mission.phase(),OrbitPhase::CountLaps);
    step(1080); step(1081);
    ASSERT_EQ(mission.phase(),OrbitPhase::Join);
    EXPECT_EQ(mission.completedLaps(),3U);
    snap=onStation(0.F);
    for (int id=1;id<5;++id) snap.agents[id].position[0]*=-1.F;
    auto station = [&](bool stale) {
        for (auto & state : snap.agents) state.timestamp=t;
        if (stale) snap.agents[4].timestamp-=1.;
        mission.update(snap);
        t+=.25;
    };
    for (int i=0;i<39;++i) station(false);
    station(true);
    for (int i=0;i<40;++i) station(false);
    EXPECT_EQ(mission.phase(),OrbitPhase::Join);
    station(false);
    EXPECT_EQ(mission.phase(),OrbitPhase::Hold);
    mission.reset();
    EXPECT_EQ(mission.phase(),OrbitPhase::Cruise);
    EXPECT_EQ(mission.completedLaps(),0U);
}

TEST(LeaderFollower, DepartureUsesForwardSlotsAndKeepsTheLargeOrbitAfterReversingAlongTrack)
{
    using collision_avoidance::guidance::OrbitPhase;
    using Stage = LeaderFollowerGuidance::RouteStage;
    using Route = LeaderFollowerGuidance::Route;
    LeaderFollowerGuidance::Orbit orbit;
    orbit.forward_route = true;
    LeaderFollowerGuidance g(20.F, 12.F, 25.F, 50.F, 9.80665F);
    g.setOrbit(orbit);
    auto snap = onStation(0.F);
    for (int id = 1; id < 5; ++id) {
        const auto cmd = g.compute(snap, id, -80.F, OrbitPhase::Join);
        EXPECT_NEAR(cmd.lateral_acceleration, 0.F, .001F);
        EXPECT_FLOAT_EQ(cmd.airspeed, 20.F);
    }
    g.compute(snap, 0, -80.F, OrbitPhase::Join);
    EXPECT_EQ(g.routeStage(), Stage::Waiting);
    const auto straight = g.compute(snap, 0, -80.F, OrbitPhase::Hold);
    EXPECT_EQ(g.routeStage(), Stage::Straight);
    EXPECT_NEAR(straight.lateral_acceleration, 0.F, .001F);
    auto & leader = snap.agents[0];
    leader.position[0] = Route::straight_m + .25*Route::curve_m;
    g.compute(snap, 0, -80.F, OrbitPhase::Hold);
    EXPECT_EQ(g.routeStage(), Stage::SCurve);
    leader.position[0] = Route::straight_m + Route::curve_m;
    const auto turning = g.compute(snap, 0, -80.F, OrbitPhase::Hold);
    EXPECT_EQ(g.routeStage(), Stage::LargeOrbit);
    EXPECT_NEAR(turning.lateral_acceleration, 20.F*20.F/Route::radius_m, .001F);
    leader.position[0] -= Route::radius_m;
    g.compute(snap, 0, -80.F, OrbitPhase::Hold);
    EXPECT_EQ(g.routeStage(), Stage::LargeOrbit);
    g.reset();
    EXPECT_EQ(g.routeStage(), Stage::Waiting);
}

TEST(LeaderFollower, SweepRequiresReadinessFreshVelocityAndTangentBeforeLeaving)
{
    using namespace collision_avoidance::guidance;
    LeaderFollowerGuidance::Orbit orbit;
    orbit.slot_step_m = 28.F;
    orbit.configureSweep(100.F, 0.F);
    ThreeLapMission mission(orbit);
    auto snap = onStation(0.F);
    snap.agents[0].timestamp = 0.;
    mission.update(snap);
    snap.agents[0].timestamp = 16.;
    mission.update(snap);
    EXPECT_EQ(mission.phase(),OrbitPhase::Cruise);  // Still short of the entry line.
    snap.agents[0].position[0] = 101.F;
    snap.agents[0].timestamp = 17.;
    mission.update(snap,false);
    EXPECT_EQ(mission.phase(),OrbitPhase::Cruise);
    snap.agents[0].timestamp = 17.1;
    mission.update(snap,true);
    ASSERT_EQ(mission.phase(),OrbitPhase::Join);  // No lap counter.
    double t=17.1;
    auto station = [&](float bearing, bool slow=false, bool stale=false) {
        snap = onStation(bearing+static_cast<float>(M_PI_2), orbit.slot_step_m);
        t+=.2;
        for (int id=0; id<5; ++id) {
            auto & state=snap.agents[id];
            state.velocity[0] -= 20.F/orbit.radius_m*state.position[1];
            state.velocity[1] += 20.F/orbit.radius_m*state.position[0];
            state.position[0] += orbit.north_m+orbit.radius_m*std::cos(bearing);
            state.position[1] += orbit.east_m+orbit.radius_m*std::sin(bearing);
            state.timestamp=t;
        }
        if (slow) snap.agents[1].velocity[0]+=2.2F;
        if (stale) snap.agents[2].timestamp-=.3;
        mission.update(snap);
    };
    for (int i=0;i<60;++i) station(-.8F,true);
    EXPECT_EQ(mission.phase(),OrbitPhase::Join);
    for (int i=0;i<52;++i) station(-.8F);
    EXPECT_EQ(mission.phase(),OrbitPhase::Aligned);
    station(-.7F,false,true);
    EXPECT_EQ(mission.phase(),OrbitPhase::Join);
    for (int i=0;i<45;++i) station(-.6F);
    station(0.F);
    EXPECT_EQ(mission.phase(),OrbitPhase::Join);
    for (int i=0;i<8;++i) station(-.2F);
    EXPECT_EQ(mission.phase(),OrbitPhase::Aligned);
    station(0.F);
    EXPECT_EQ(mission.phase(),OrbitPhase::Hold);
    mission.reset();
    EXPECT_EQ(mission.phase(),OrbitPhase::Cruise);
}

TEST(LeaderFollower, SweepEllipseIsTangentAndCompletesOnlyAfterPhysicalCircuit)
{
    using namespace collision_avoidance::guidance;
    using Route = LeaderFollowerGuidance::Route;
    LeaderFollowerGuidance::Orbit orbit;
    orbit.configureSweep(0.F, 0.F);
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    g.setOrbit(orbit);
    auto snap = onStation(static_cast<float>(M_PI_2));
    auto & own = snap.agents[0];
    g.compute(snap,0,-80.F,OrbitPhase::Hold);
    own.position[1]=Route::straight_m+Route::curve_m+2.F;
    g.compute(snap,0,-80.F,OrbitPhase::Hold);
    EXPECT_EQ(g.routeStage(),LeaderFollowerGuidance::RouteStage::SCurve);
    for (int i=0; i<=361; ++i) {
        const float angle=i*M_PI/180.;
        const float a=Route::major_m, b=Route::minor_m;
        own.position[0]=b*(std::cos(angle)-1.F);
        own.position[1]=Route::straight_m+Route::curve_m+Route::bridge_m+a*std::sin(angle);
        const float norm=std::hypot(b*std::sin(angle),a*std::cos(angle));
        own.velocity={-20.F*b*std::sin(angle)/norm,20.F*a*std::cos(angle)/norm,0.F};
        const auto cmd=g.compute(snap,0,-80.F,OrbitPhase::Hold);
        EXPECT_EQ(g.routeStage(),LeaderFollowerGuidance::RouteStage::Ellipse);
        EXPECT_NEAR(cmd.lateral_acceleration,400.F*a*b/(norm*norm*norm),.001F);
        if (i<360) EXPECT_LT(g.ellipseTurns(),1.);
    }
    EXPECT_GT(g.ellipseTurns(),1.);
    g.reset();
    EXPECT_EQ(g.ellipseTurns(),0.);
}

TEST(LeaderFollower, SweepValidatesDistanceAndUsesItForAllFourFollowers)
{
    using namespace collision_avoidance::guidance;
    LeaderFollowerGuidance::Orbit orbit;
    EXPECT_FLOAT_EQ(orbit.slot_step_m, 50.F);
    orbit.configureSweep(0.F, 0.F);
    for (int id=1; id<=4; ++id) {
        LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
        orbit.slot_step_m = 0.F;
        EXPECT_THROW(g.setOrbit(orbit), std::invalid_argument);
        orbit.slot_step_m = 28.F;
        g.setOrbit(orbit);
        auto snap = onStation(0.F, orbit.slot_step_m);
        g.compute(snap, id, -80.F, OrbitPhase::Join);
        for (auto &agent : snap.agents) agent.timestamp += 180.;
        const auto out = g.compute(snap, id, -80.F, OrbitPhase::Join);
        EXPECT_FALSE(out.is_fallback);
        EXPECT_NEAR(out.airspeed, 20.F, 1.e-4F);
        EXPECT_NEAR(out.lateral_acceleration, 0.F, 1.e-4F);
    }
}

TEST(LeaderFollower, SweepProjectionOnlyConstrainsFreshRejoinDuringJoin)
{
    using collision_avoidance::guidance::OrbitPhase;
    LeaderFollowerGuidance g(20.F,12.F,25.F,50.F,9.80665F);
    LeaderFollowerGuidance::Orbit orbit{};
    orbit.configureSweep(0.F,0.F);
    orbit.slot_step_m = 28.F;
    g.setOrbit(orbit);
    auto s = onStation(0.F,28.F);
    auto & other = s.agents[2];
    other.position = s.agents[1].position;
    other.position[0] += 28.F;
    other.velocity[0] = 16.F;
    EXPECT_FLOAT_EQ(g.compute(s,1,-80.F,OrbitPhase::Join).airspeed,20.F);
    // The peer ahead limits north velocity to 16. The leader behind-left
    // requires north + east >= 20, so their nearest intersection is (16,4).
    const auto joined = g.compute(s,1,-80.F,OrbitPhase::Join,true);
    EXPECT_NEAR(joined.airspeed,std::hypot(16.F,4.F),1.e-4F);
    EXPECT_GT(joined.lateral_acceleration,0.F);
    EXPECT_FLOAT_EQ(g.compute(s,1,-80.F,OrbitPhase::Hold,true).airspeed,20.F);
    other.timestamp -= 1.;
    EXPECT_FLOAT_EQ(g.compute(s,1,-80.F,OrbitPhase::Join,true).airspeed,20.F);
    other.timestamp = s.agents[1].timestamp;
    other.velocity[0] = -35.F;
    EXPECT_FLOAT_EQ(g.compute(s,1,-80.F,OrbitPhase::Join,true).airspeed,20.F);
    EXPECT_EQ(g.rejoinStats().evaluated,3U);
    EXPECT_EQ(g.rejoinStats().projected,1U);
    EXPECT_EQ(g.rejoinStats().infeasible,1U);
    g.reset();
    EXPECT_EQ(g.rejoinStats().evaluated,0U);
}

TEST(RejoinVelocity, LeaderlessGroupUsesPeersBeyondIndexFourAndPreservesLimits)
{
    using namespace collision_avoidance::guidance;
    ControlSnapshot s{};
    s.num_agents = 7;
    auto & self = s.agents[5];
    self.timestamp = 1.;
    self.velocity = {20.F,0.F,0.F};
    auto & other = s.agents[6];
    other.update_state = true;
    other.timestamp = 1.;
    other.position = {28.F,0.F,0.F};
    other.velocity = {16.F,0.F,0.F};
    collision_avoidance::types::FwSetpoint out{};
    out.is_fallback = false;
    out.course = 0.F;
    out.airspeed = 20.F;
    out.height_rate = 1.F;
    out.lateral_acceleration = 0.F;
    EXPECT_EQ(projectFlockingRejoin(s,5,28.F,.0333F,12.F,25.F,10.F,out),Projection::Projected);
    EXPECT_NEAR(out.airspeed,std::hypot(16.F,1.F),1.e-4F);
    EXPECT_FLOAT_EQ(out.height_rate,1.F);
    EXPECT_FLOAT_EQ(out.lateral_acceleration,0.F);
    other.position = {0.F,28.F,0.F};
    other.velocity = {0.F,-4.F,0.F};
    EXPECT_EQ(projectFlockingRejoin(s,5,28.F,.0333F,12.F,25.F,10.F,out),Projection::Projected);
    EXPECT_FLOAT_EQ(out.lateral_acceleration,-10.F);
    EXPECT_GE(out.airspeed,12.F);
    EXPECT_LE(out.airspeed,25.F);
}
