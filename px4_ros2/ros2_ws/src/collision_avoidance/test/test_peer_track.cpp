#include <gtest/gtest.h>
#include <collision_avoidance/formation/PeerTrack.hpp>
#include <collision_avoidance/selection/PeerExecutionState.hpp>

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

TEST(PeerTrack, RetainsCausalObservationWhenMultipleNewerSamplesLeadCommonFrame)
{
    PeerTrack track;
    for (int i=0; i<30; ++i)
        track.observeOdometry(start + 8'000*i, {{.16f*i,0,0},{20,0,0}}, 0);
    PoseVel result;
    std::uint64_t source{};
    const auto frame = start + 100'000;
    ASSERT_NE(track.at(frame, predictor, result, nullptr, &source), Model::Unavailable);
    EXPECT_EQ(source, start + 96'000);
    EXPECT_NEAR(result.pos.x(), 2.f, 1.e-5f);
    track.observeOdometry(start + 240'000, {{100,0,0},{20,0,0}}, 1);
    EXPECT_EQ(track.at(frame, predictor, result), Model::Unavailable);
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

TEST(PeerTrack, SharesMeasuredMotionOnceAndAdvancesOnlyTheRemainingTime)
{
    using namespace collision_avoidance;
    PeerTrack track;
    TrajectoryIntentSender sender(predictor, makeLevelTurnCandidateTable(20, 100));
    TrajectoryIntentReceiver receiver(predictor);
    TrajectoryUncertainty uncertainty;
    TrajectoryIntentPacket packet;
    PredictState initial{0,0,100,20,0,0,0,0};
    PredictStateCovariance prior{};
    for (int k=0; k<7; ++k) prior[k*7+k] = .02F;
    ASSERT_TRUE(sender.buildForSelectedCandidate(start, 6, initial, prior, packet, 20));
    packet.source_execution_input = {20, std::numeric_limits<float>::quiet_NaN(), 0, 0};
    packet.source_execution_input_available = true;
    ReceivedTrajectoryIntent intent;
    ASSERT_TRUE(receiver.receive(packet, intent));
    track.observeIntent(packet);
    track.observeOdometry(start+30'000, {{1.6F,2,-100},{20,0,0}}, 0);
    formation::AlignedPeerState aligned;
    PoseVel motion;
    ASSERT_EQ(track.at(start+40'000, predictor, motion, &aligned), Model::ExecutionInput);
    ASSERT_EQ(aligned.source_us, start);
    ASSERT_EQ(aligned.aligned_us, start+40'000);
    EXPECT_NEAR(aligned.state.p_n, 1.8F, 1.e-5F);
    EXPECT_FLOAT_EQ(aligned.state.p_e, motion.pos.y());
    selection::PeerExecutionState cache;
    cache.observe(aligned);
    PredictState state;
    PredictStateCovariance p;
    const auto resolve = [&](std::uint64_t at) {
        return cache.resolve(intent, at, receiver, predictor, uncertainty, state, p);
    };
    ASSERT_TRUE(resolve(start+40'000));
    EXPECT_FLOAT_EQ(state.p_n, motion.pos.x());
    EXPECT_FLOAT_EQ(state.p_e, 2);
    const auto expected_covariance = p;
    ASSERT_TRUE(resolve(start+40'000));
    EXPECT_EQ(cache.shared, 1U);
    EXPECT_EQ(cache.hits, 1U);
    EXPECT_EQ(p, expected_covariance);
    ASSERT_TRUE(resolve(start+50'000));
    EXPECT_NEAR(state.p_n, 2.F, 1.e-5F);
    EXPECT_FLOAT_EQ(state.p_e, 2);
    EXPECT_TRUE(TrajectoryUncertainty::covarianceIsFiniteAndPsd(p));
    // A newer formation observation may not pull an older decision forward.
    ASSERT_TRUE(resolve(start+20'000));
    EXPECT_NEAR(state.p_n, .4F, 1.e-5F);
    EXPECT_NEAR(state.p_e, 0.F, 1.e-6F);
    EXPECT_FALSE(resolve(start-1));
    EXPECT_FALSE(resolve(start+1'000'001));
    cache.beginPass();
    intent.selection_epoch++;
    ASSERT_TRUE(resolve(start+40'000));
    EXPECT_NEAR(state.p_e, 0.F, 1.e-6F);
    cache.beginPass();
    intent.selection_epoch--;
    intent.source_execution_input.a_lat_cmd = 2;
    ASSERT_TRUE(resolve(start+40'000));
    EXPECT_LT(state.p_e, .1F);
    EXPECT_EQ(cache.shared, 2U);
}
