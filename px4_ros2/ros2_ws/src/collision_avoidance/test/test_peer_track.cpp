#include <gtest/gtest.h>
#include <collision_avoidance/formation/PeerTrack.hpp>

namespace {
using collision_avoidance::formation::PeerTrack;
using namespace collision_avoidance::estimation;
using Model = PeerTrack::Model;
const TrajectoryPredict predictor{PredictParams{}};
constexpr std::uint64_t start = 5'000'000;

TEST(PeerTrack, UsesOnlyCausalFreshObservationsAndResetsDerivative)
{
    PeerTrack track;
    PoseVel result;
    track.observeOdometry(start, {{0,0,0},{20,0,0}}, 0);
    EXPECT_EQ(track.at(start-1, predictor, result), Model::Unavailable);
    EXPECT_EQ(track.at(start+50'000, predictor, result), Model::Velocity);
    EXPECT_NEAR(result.pos.x(), 1., 1e-5);
    track.observeOdometry(start+100'000, {{2.01f,0,0},{20.2f,0,0}}, 0);
    EXPECT_EQ(track.at(start+90'000, predictor, result), Model::Velocity);
    EXPECT_EQ(track.at(start+300'000, predictor, result), Model::Acceleration);
    EXPECT_NEAR(result.pos.x(), 2.01+20.2*.2+.5*2.*.2*.2, 1e-5);
    track.observeOdometry(start+200'000, {{100,0,0},{15,0,0}}, 1);
    track.observeOdometry(start+150'000, {{-10,0,0},{-15,0,0}}, 0);
    EXPECT_EQ(track.at(start+300'000, predictor, result), Model::Velocity);
    EXPECT_NEAR(result.pos.x(), 101.5, 1e-5);
    EXPECT_EQ(track.at(start+200'000+PeerTrack::lifetime_us, predictor, result), Model::Unavailable);
}

TEST(PeerTrack, HighNormalAccelerationTurnsAboutCenterWithEitherSign)
{
    for (float sign : {-1.f,1.f}) {
        PeerTrack track;
        PoseVel result;
        track.observeOdometry(start, {{-2,0,0},{20,-sign,0}}, 0);
        track.observeOdometry(start+100'000, {{0,0,0},{20,0,0}}, 0);
        ASSERT_EQ(track.at(start+300'000, predictor, result), Model::Turn);
        EXPECT_NEAR(result.pos.x(), 40.*std::sin(.1), 1e-5);
        EXPECT_NEAR(result.pos.y(), sign*40.*(1.-std::cos(.1)), 1e-5);
        EXPECT_NEAR(result.vel.norm(), 20., 1e-5);
    }
}

TEST(PeerTrack, SelectsOnlyThePublishedControlCurveAndReanchorsOnMeasurement)
{
    PeerTrack track;
    PoseVel result;
    const auto nan = std::numeric_limits<float>::quiet_NaN();
    TrajectoryIntentPacket p{};
    p.source_timestamp_us=start;
    p.initial_state={0,0,0,20,0,0,0};
    p.source_execution_input={20,nan,0,0};
    p.candidate_input={20,nan,0,4};
    p.source_execution_input_available=true;
    p.compressed_mean={{0,0,0},{20,0,0},{30,0,0},{60,0,0},{90,0,0},{20,0,0}};
    track.observeIntent(p);
    EXPECT_TRUE(track.hasExecutionAfterOdometryAt(start));
    EXPECT_FALSE(track.hasExecutionAfterOdometryAt(start-1));
    EXPECT_FALSE(track.hasExecutionAfterOdometryAt(start+PeerTrack::lifetime_us));
    EXPECT_EQ(track.at(start+100'000,predictor,result),Model::ExecutionInput);
    p.candidate_input=p.source_execution_input;
    track.observeIntent(p);
    EXPECT_EQ(track.at(start+100'000,predictor,result),Model::SharedTrajectory);
    EXPECT_NEAR(result.pos.x(),2.,1e-5);
    track.observeOdometry(start+100'000, {{3,1,0},{21,0,0}}, 0);
    EXPECT_FALSE(track.hasExecutionAfterOdometryAt(start+200'000));
    EXPECT_EQ(track.at(start+200'000,predictor,result),Model::SharedTrajectory);
    EXPECT_NEAR(result.pos.x(),5.1,1e-5);
    EXPECT_NEAR(result.pos.y(),1.,1e-5);
    p.source_timestamp_us+=200'000;
    p.source_execution_input_available=false;
    track.observeIntent(p);
    EXPECT_EQ(track.at(start+250'000,predictor,result),Model::Velocity);
    EXPECT_EQ(track.at(start+PeerTrack::lifetime_us+200'000,predictor,result),Model::Unavailable);
}
}
