#include <gtest/gtest.h>
#include <collision_avoidance/selection/ExecutionCommandHistory.hpp>
#include <collision_avoidance/selection/ExecutionDcpa.hpp>
#include <collision_avoidance/selection/DcpaOdometry.hpp>
#include <collision_avoidance/selection/RecoveryGuidance.hpp>
#include <collision_avoidance/selection/CpaGuardReturn.hpp>
#include <collision_avoidance/selection/DcpaTermination.hpp>
namespace collision_avoidance::selection {
using CPA=CpaGuardReturn;
TEST(ExecutionSeparation, QualifiesUnsafeReversalAgainstClosestPublishedPath) {
    EXPECT_FALSE(preservesSeparationFloor(11.95, 2.80, 10.0));
    EXPECT_FALSE(preservesSeparationFloor(11.0, 10.0, 10.0));
    EXPECT_TRUE(preservesSeparationFloor(2.92, 4.86, 10.0));
    EXPECT_TRUE(preservesSeparationFloor(20.0, 15.0, 10.0));
    EXPECT_TRUE(preservesSeparationFloor(9.0, 9.0, 10.0));
    EXPECT_FALSE(preservesSeparationFloor(NAN, 15.0, 10.0));
}
TEST(CpaGuard, FutureHalfLine) {
    EXPECT_DOUBLE_EQ(CPA::closest({100,3,4},{-1,0,0}),5.);
    EXPECT_DOUBLE_EQ(CPA::closest({-12,0,5},{-1,0,0}),13.);
    EXPECT_DOUBLE_EQ(CPA::closest({0,3,4},{0,0,0}),5.);
    EXPECT_DOUBLE_EQ(CPA::closest({60,0,0},{-.01,0,0}),0.);
}
TEST(CpaGuard, NoInvalidGeometry) {
    EXPECT_FALSE(std::isfinite(CPA::closest({NAN,0,0},{1,0,0})));
    EXPECT_FALSE(std::isfinite(CPA::closest({1,0,0},{0,INFINITY,0})));
}
TEST(CpaGuard, EntryBudgetIsFrozenAndPerPair) {
    CPA c;
    CPA::Budgets b{}; b[1]=12.;b[2]=17.;
    c.capture(1,b); b[1]=100;
    EXPECT_DOUBLE_EQ(c.margin(1,1,{12,0,0},{0,1,0}),0.);
    EXPECT_DOUBLE_EQ(c.margin(1,2,{12,0,0},{0,1,0}),-5.);
    EXPECT_FALSE(std::isfinite(c.margin(1,0,{12,0,0},{0,1,0})));
    EXPECT_FALSE(std::isfinite(c.margin(2,1,{12,0,0},{0,1,0})));
    c.capture(2,b);
    EXPECT_FALSE(std::isfinite(c.margin(1,1,{12,0,0},{0,1,0})));
}
TEST(CpaGuard, TransitionAndCpaIndependentVetoes) {
    CpaGuardCheck r{};
    r.current_safe=r.fresh=true;
    r.cpa_margin=0.;r.transition_ad=r.selected_ad=1.;
    CPA::decide(r,1.);
    EXPECT_FALSE(r.permitted); EXPECT_TRUE(r.transition_safe);
    r.cpa_margin=.01;
    CPA::decide(r,1.);
    EXPECT_TRUE(r.permitted);
    for (auto v:{.999,-1.,double(NAN),double(INFINITY)}) {
        auto a=r;a.transition_ad=v;CPA::decide(a,1.);EXPECT_FALSE(a.permitted);
        auto b=r;b.selected_ad=v;CPA::decide(b,1.);EXPECT_FALSE(b.permitted);
    }
    r.current_safe=false; CPA::decide(r,1.);EXPECT_FALSE(r.permitted);
    r.current_safe=true;r.fresh=false; CPA::decide(r,1.);EXPECT_FALSE(r.permitted);
}
TEST(CpaGuard, RejectFutureStaleOrAbsent) {
    EXPECT_TRUE(CPA::fresh(200,100,100));
    EXPECT_FALSE(CPA::fresh(200,99,100));
    EXPECT_FALSE(CPA::fresh(200,201,100));
    EXPECT_FALSE(CPA::fresh(50,0,100));
}
TEST(CpaGuard, GuardContinuityAndNewRequest) {
    ManeuverActivationController c(250,100);
    ManeuverActivationSample x{};
    x.valid=x.cpa_guard=true;x.minimum_ad_m=-1.;x.unsafe_threat_mask=2;
    x.selected_candidate_input_revision=2;
    x.timestamp_us=100;ASSERT_TRUE(c.update(x).just_activated);
    x.minimum_ad_m=2.;x.allow_deactivation=true;
    for (auto t:{150,250,350}) {x.timestamp_us=t;ASSERT_TRUE(c.update(x).active);}
    ASSERT_TRUE(c.replaceActiveCommand(1,3,{}));
    for (auto t:{400,500,600}) {x.timestamp_us=t;ASSERT_TRUE(c.update(x).active);}
    x.timestamp_us=650;x.allow_deactivation=false;ASSERT_TRUE(c.update(x).active);
    x.allow_deactivation=true;
    for (auto t:{700,800,900}) {x.timestamp_us=t;ASSERT_TRUE(c.update(x).active);}
    x.timestamp_us=950;auto end=c.update(x);
    EXPECT_TRUE(end.just_deactivated);
    EXPECT_EQ(end.deactivation_reason,ManeuverDeactivationReason::CpaAndTransitionSafe);
    x.timestamp_us=1000;x.minimum_ad_m=-1.;x.allow_deactivation=false;
    EXPECT_TRUE(c.update(x).just_activated);
}
} // namespace


namespace collision_avoidance::selection
{
TEST(DcpaTermination, FreezesFirstThresholdForEachThreatUntilReset)
{
    DcpaTermination stage;
    DcpaTermination::Budgets criterion{};
    criterion[1] = 12.;
    criterion[2] = 17.;
    stage.addThreats(100, 1U << 1, criterion);
    ASSERT_EQ(stage.affected(), 2U);
    EXPECT_FALSE(stage.pairClear(1, 150, 150, 100, {120,12,0}, {-1,0,0}));
    EXPECT_FALSE(stage.pairClear(1, 150, 150, 100, {120,0,0}, {-1,0,0}));
    EXPECT_TRUE(stage.pairClear(1, 150, 150, 100, {120,12,5}, {-1,0,0}));
    criterion[1] = 20.;
    criterion[2] = 15.;
    stage.addThreats(200, 6U, criterion);
    EXPECT_EQ(stage.affected(), 6U);
    EXPECT_TRUE(stage.pairClear(1, 250, 250, 100, {13,0,0}, {0,0,0}));
    EXPECT_FALSE(stage.pairClear(2, 250, 250, 100, {14,0,0}, {1,0,0}));
    EXPECT_TRUE(stage.pairClear(2, 250, 250, 100, {16,0,0}, {1,0,0}));
    stage = {};
    EXPECT_EQ(stage.affected(), 0U);
    stage.addThreats(300, 2U, criterion);
    EXPECT_FALSE(stage.pairClear(1, 350, 350, 100, {13,0,0}, {0,0,0}));
}

TEST(DcpaTermination, RequiresNewTimeAlignedDataAndValidCriterion)
{
    DcpaTermination stage;
    DcpaTermination::Budgets criterion{};
    criterion[1] = 10.;
    criterion[2] = NAN;
    stage.addThreats(100, 6U, criterion);
    const auto clear = [&](unsigned id, std::uint64_t time) {
        return stage.pairClear(id, 250, time, 100, {90,0,0}, {1,0,0});
    };
    EXPECT_FALSE(clear(1, 0));
    EXPECT_FALSE(clear(1, 149));
    EXPECT_TRUE(clear(1, 150));
    EXPECT_FALSE(clear(1, 251));
    EXPECT_FALSE(clear(2, 250));
    EXPECT_FALSE(clear(3, 250));
    EXPECT_FALSE(stage.pairClear(1, 150, 100, 100, {90,0,0}, {1,0,0}));
    EXPECT_FALSE(stage.pairClear(1, 150, 150, 100, {90,0,0}, {NAN,0,0}));
}

TEST(RecoveryReentry, OnlyAbortedRecoveryRequiresANewRoundOfReports)
{
    RecoveryReentry gate;
    constexpr std::uint64_t period = 50'000;
    gate.reject(false);
    EXPECT_TRUE(gate.allow(100'000, period, 80'000));  // No first-entry delay.
    gate.reject(true);
    EXPECT_FALSE(gate.allow(150'000, period, 140'000));
    EXPECT_FALSE(gate.allow(150'000, period, 150'000));  // Duplicate decision.
    EXPECT_FALSE(gate.allow(199'999, period, 170'000));
    EXPECT_FALSE(gate.allow(200'000, period, 150'000));  // One unchanged peer.
    EXPECT_TRUE(gate.allow(201'000, period, 150'001));
    EXPECT_TRUE(gate.allow(201'001, period, 150'001));  // Already executing.
}

TEST(RecoveryReentry, FailedChecksAndObservationGapsRestartConfirmation)
{
    RecoveryReentry gate;
    constexpr std::uint64_t period = 50'000;
    gate.reject(true);
    EXPECT_FALSE(gate.allow(150'000, period, 130'000));
    gate.reject(false);
    EXPECT_FALSE(gate.allow(210'000, period, 200'000));
    EXPECT_FALSE(gate.allow(310'001, period, 300'000));
    EXPECT_FALSE(gate.allow(305'000, period, 300'000));
    EXPECT_TRUE(gate.allow(355'000, period, 345'000));
    gate.reject(true);
    gate = {};  // A separate avoidance episode starts with no retry debt.
    EXPECT_TRUE(gate.allow(410'000, period, 390'000));
}

TEST(RecoveryGuidance, NominalStepMovesTowardGuidanceAndObeysBankAndSlewLimits)
{
    using Input = estimation::PredictInput;
    RecoveryGuidance control{};
    estimation::PredictParams limits{};
    const Input latch{20.F, 100.F, 1.F, 0.F};
    Input out{};
    constexpr double g = 9.81;
    const auto accept = [](const Input &) { return true; };
    const auto deg = [](float a) { return std::atan2(double(a), 9.81) * 180. / std::acos(-1.); };
    ASSERT_TRUE(control.stepTowardNominal(latch, 10.F, 100'000, 50'000, limits, g, accept, out));
    EXPECT_NEAR(deg(out.a_lat_cmd), 3., 1.e-5);
    EXPECT_EQ(out.V_cmd, latch.V_cmd);
    EXPECT_EQ(out.h_cmd, latch.h_cmd);
    EXPECT_EQ(out.h_dot_cmd, latch.h_dot_cmd);
    control = {100'000, 0.F, out};
    ASSERT_TRUE(control.stepTowardNominal(latch, -5.F, 110'000, 50'000, limits, g, accept, out));
    EXPECT_NEAR(deg(out.a_lat_cmd), 2.4, 1.e-5);
    // A delayed tick gets at most one step. A small target is reached without overshoot.
    ASSERT_TRUE(control.stepTowardNominal(latch, 10.F, 199'999, 50'000, limits, g, accept, out));
    EXPECT_NEAR(deg(out.a_lat_cmd), 6., 1.e-5);
    ASSERT_TRUE(control.stepTowardNominal(latch, .2F, 150'000, 50'000, limits, g, accept, out));
    EXPECT_FLOAT_EQ(out.a_lat_cmd, .2F);
    control.input.a_lat_cmd = 4.4F;
    ASSERT_TRUE(control.stepTowardNominal(latch, 9.F, 150'000, 50'000, limits, g, accept, out));
    EXPECT_NEAR(deg(out.a_lat_cmd), 25., 1.e-5);
}

TEST(RecoveryGuidance, TransitionUsesPublishedBankAndCanReachNominalBeyondRecoveryBankCap)
{
    constexpr double gravity = 9.81;
    constexpr std::uint64_t period = 50'000;
    estimation::PredictParams limits{};
    const estimation::PredictInput latch{20.F, 100.F, 0.F, -10.F};
    auto published = latch;
    published.a_lat_cmd = 5.F;
    const float target = 8.5F;
    RecoveryGuidance recovery{};
    estimation::PredictInput next{};
    const auto accept = [](const auto &) { return true; };
    EXPECT_FALSE(RecoveryGuidance::canReachNominal(published.a_lat_cmd, target, period, limits, gravity));
    for (unsigned frame = 1; frame < 8; ++frame) {
        ASSERT_TRUE(recovery.stepTowardNominal(latch, target, frame * period, period, limits, gravity,
            accept, next, RecoveryMode::ReachableBankFive, &published));
        EXPECT_TRUE(RecoveryGuidance::canReachNominal(published.a_lat_cmd, next.a_lat_cmd, period, limits, gravity));
        EXPECT_GE(next.a_lat_cmd, published.a_lat_cmd);
        published = next;
        recovery = {frame * period, 0.F, next};
    }
    EXPECT_FLOAT_EQ(published.a_lat_cmd, target);
    EXPECT_FALSE(RecoveryGuidance::canReachNominal(target, std::numeric_limits<float>::quiet_NaN(), period, limits, gravity));
}

TEST(RecoveryGuidance, FiveCandidatesTryNearestToNominalFirstInTheirOwnUnits)
{
    using Input = estimation::PredictInput;
    const Input latch{20, 100, 0, 0};
    const double g = 9.80665;
    const double radians = std::acos(-1.) / 180.;
    const float target = -6.F;
    for (const auto mode : {RecoveryMode::ReachableBankFive, RecoveryMode::FullInputFive}) {
        RecoveryGuidance control{};
        Input out{};
        int calls = 0;
        const auto certify = [&](const Input & command) {
            const double fraction = (5 - calls++) / 5.;
            const double expected = mode == RecoveryMode::ReachableBankFive
                ? g * std::tan(-3. * radians * fraction) : target * fraction;
            EXPECT_NEAR(command.a_lat_cmd, expected, 1.e-6);
            EXPECT_EQ(command.V_cmd, latch.V_cmd);
            EXPECT_EQ(command.h_cmd, latch.h_cmd);
            EXPECT_EQ(command.h_dot_cmd, latch.h_dot_cmd);
            return calls == 3;
        };
        ASSERT_TRUE(control.stepTowardNominal(latch, target, 100'000, 50'000,
            {}, g, certify, out, mode));
        EXPECT_EQ(calls, 3);
        EXPECT_NEAR(out.a_lat_cmd, mode == RecoveryMode::ReachableBankFive
            ? g * std::tan(-1.8 * radians) : target * .6, 1.e-6);
    }
}

TEST(RecoveryGuidance, BothGridsRecertifyHoldAndSkipDuplicateInputs)
{
    using Input = estimation::PredictInput;
    const Input latch{20, 100, 0, -3};
    const Input prior{20, 100, 0, 2};
    for (const auto mode : {RecoveryMode::ReachableBankFive, RecoveryMode::FullInputFive}) {
        const RecoveryGuidance control{100'000, 0.F, prior};
        Input out{};
        int calls = 0;
        const auto hold = [&](const Input & command) {
            ++calls;
            return command.a_lat_cmd == prior.a_lat_cmd;
        };
        ASSERT_TRUE(control.stepTowardNominal(latch, 6, 150'000, 50'000, {}, 9.81, hold, out, mode));
        EXPECT_EQ(calls, 6);
        EXPECT_FLOAT_EQ(out.a_lat_cmd, prior.a_lat_cmd);
        const auto reject = [&](const Input &) { ++calls; return false; };
        calls = 0;
        EXPECT_FALSE(control.stepTowardNominal(latch, 2, 150'000, 50'000, {}, 9.81, reject, out, mode));
        EXPECT_EQ(calls, 1);
        calls = 0;
        EXPECT_FALSE(control.stepTowardNominal(latch, 6, 100'000, 50'000, {}, 9.81, reject, out, mode));
        EXPECT_EQ(calls, 1);
    }
}

TEST(RecoveryGuidance, StartsAtTheActuatorLimitWhenTurnTableRoundsUp)
{
    using Input = estimation::PredictInput;
    const estimation::PredictParams limits{};
    const Input latch{20, 100, 0, std::nextafter(limits.a_lat_max, 100.F)};
    const RecoveryGuidance control{};
    Input out{};
    ASSERT_TRUE(control.stepTowardNominal(latch, -latch.a_lat_cmd, 100'000, 50'000,
        limits, 9.80665, [](const Input &) { return true; }, out));
    EXPECT_LT(out.a_lat_cmd, limits.a_lat_max);
    EXPECT_NEAR(std::atan2(out.a_lat_cmd, 9.80665) * 180. / std::acos(-1.), 47., 1.e-5);
}

TEST(RecoveryGuidance, RechecksPreviousCommandOnlyAfterRejectedStep)
{
    using Input = estimation::PredictInput;
    estimation::PredictParams limits{};
    const Input latch{20, 100, 0, 4};
    const Input prior{20, 100, 0, 2};
    RecoveryGuidance control{100'000, 0.F, prior};
    Input out{};
    int calls = 0;
    bool hold_safe = true;
    const auto check = [&](const Input & command) {
        if (++calls == 1) {
            EXPECT_LT(command.a_lat_cmd, prior.a_lat_cmd);
            return false;
        }
        EXPECT_EQ(command.a_lat_cmd, prior.a_lat_cmd);
        return hold_safe;
    };
    ASSERT_TRUE(control.stepTowardNominal(latch, 0, 150'000, 50'000, limits, 9.81, check, out));
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(out.a_lat_cmd, prior.a_lat_cmd);
    calls = 0;
    hold_safe = false;
    EXPECT_FALSE(control.stepTowardNominal(latch, 0, 150'000, 50'000, limits, 9.81, check, out));
    EXPECT_EQ(calls, 2);
    calls = 0;
    Input changed = latch;
    changed.V_cmd += 1.F;
    EXPECT_FALSE(control.stepTowardNominal(changed, 0, 150'000, 50'000, limits, 9.81, check, out));
    EXPECT_EQ(calls, 1);
}

TEST(RecoveryGuidance, NoReuseOnEntryExpiredHistoryOrRepeatedStamp)
{
    using Input = estimation::PredictInput;
    estimation::PredictParams limits{};
    const Input latch{20, 100, 0, 4};
    RecoveryGuidance control{};
    Input out{};
    int calls = 0;
    const auto reject = [&](const Input &) { ++calls; return false; };
    EXPECT_FALSE(control.stepTowardNominal(latch, 0, 100'000, 50'000, limits, 9.81, reject, out));
    EXPECT_EQ(calls, 1);
    control = {100'000, 0.F, latch};
    EXPECT_FALSE(control.stepTowardNominal(latch, 0, 100'000, 50'000, limits, 9.81, reject, out));
    EXPECT_EQ(calls, 2);
    EXPECT_FALSE(control.stepTowardNominal(latch, 0, 200'001, 50'000, limits, 9.81, reject, out));
    EXPECT_FALSE(control.stepTowardNominal(latch, 0, 99'999, 50'000, limits, 9.81, reject, out));
    EXPECT_FALSE(control.stepTowardNominal(latch, NAN, 150'000, 50'000, limits, 9.81, reject, out));
    EXPECT_EQ(calls, 2);
}

TEST(RecoveryGuidance, DampsRollAndPreservesLongitudinalInputs)
{
    RecoveryGuidance control{};
    estimation::PredictState own{0, 0, 100, 20, 0, 0, 0.2F};
    estimation::PredictParams limits{};
    estimation::PredictInput latch{20, 100, 1, 0}, out{};
    ASSERT_TRUE(control.propose(RecoveryMode::RollDamping, own, NAN, latch,
        100000, 50000, limits, 9.81, out));
    EXPECT_LT(out.a_lat_cmd, 0);
    EXPECT_NEAR(std::atan(out.a_lat_cmd / 9.81), -0.05235988, 1e-6);
    EXPECT_EQ(out.V_cmd, latch.V_cmd);
    EXPECT_EQ(out.h_cmd, latch.h_cmd);
    EXPECT_EQ(out.h_dot_cmd, latch.h_dot_cmd);
    control = {100000, own.phi, out};
    own.phi = 0.25F;
    ASSERT_TRUE(control.propose(RecoveryMode::RollDamping, own, NAN, latch,
        150000, 50000, limits, 9.81, out));
    EXPECT_NEAR(std::atan(out.a_lat_cmd / 9.81), -0.10471976, 1e-6);
    EXPECT_FALSE(control.propose(RecoveryMode::RollDamping, own, 0, latch,
        99999, 50000, limits, 9.81, out));
}

TEST(RecoveryGuidance, AlignmentWrapsAndRejectsInvalidHeadings)
{
    RecoveryGuidance control{};
    estimation::PredictState own{0, 0, 100, 20, 3.13F, 0, 0};
    estimation::PredictInput latch{20, 100, 0, 0}, out{};
    auto propose = [&](float target) {
        return control.propose(RecoveryMode::NearestAlignment, own, target,
            latch, 100000, 50000, {}, 9.81, out);
    };
    ASSERT_TRUE(propose(-3.13F));
    EXPECT_GT(out.a_lat_cmd, 0);
    own.psi = -3.13F;
    ASSERT_TRUE(propose(3.13F));
    EXPECT_LT(out.a_lat_cmd, 0);
    own.psi = 0;
    ASSERT_TRUE(propose(3.14159265F));
    EXPECT_FLOAT_EQ(out.a_lat_cmd, 0);
    EXPECT_FALSE(propose(NAN));
    EXPECT_FALSE(control.propose(RecoveryMode::Disabled, own, 0, latch,
        100000, 50000, {}, 9.81, out));
    own.h_dot = 21;
    EXPECT_FALSE(propose(0));
}
TEST(DcpaOdometry, UsesCommonTimeAndOnlyPostTriggerSamples)
{
    DcpaTermination episode;
    DcpaTermination::Budgets budget{};
    budget[1] = 12.;
    episode.addThreats(100000, 2U, budget);
    DcpaOdometry tracks;
    const auto clear = [&](std::uint64_t t) { return tracks.clear(episode, 0, t, 100000); };
    tracks.observe({0, 160000, {0,0,0}, {100,0,0}, 0, true});
    EXPECT_FALSE(clear(200000)); // Absent peer.
    tracks.observe({1, 100000, {30,0,0}, {100,0,0}, 0, true});
    EXPECT_FALSE(clear(200000)); // The triggering sample cannot release itself.
    tracks.observe({1, 170000, {12.5F,0,0}, {100,0,0}, 0, true});
    EXPECT_FALSE(clear(200000)); // Aligned range is 11.5 m.
    tracks.observe({1, 180000, {15,0,0}, {100,0,0}, 0, true});
    EXPECT_TRUE(clear(200000)); // Aligned range is 13 m.
    tracks.observe({1, 175000, {0,0,0}, {100,0,0}, 0, true});
    tracks.observe({1, 201000, {1,0,0}, {100,0,0}, 0, true});
    EXPECT_TRUE(clear(200000)); // Late and future packets cannot overwrite the chosen sample.
    EXPECT_FALSE(clear(201000));
    tracks.observe({1, 211000, {30,0,0}, {100,0,0}, 1, true});
    EXPECT_FALSE(clear(200000)); // Reset discards the old reference.
    EXPECT_TRUE(clear(260000));
    EXPECT_FALSE(clear(260001)); // Stale ownship.
}

TEST(DcpaOdometry, RejectsStaleOrInvalidAffectedPeersAndUsesVerticalMotion)
{
    DcpaTermination episode;
    DcpaTermination::Budgets budget{};
    budget[1] = budget[2] = 10.;
    episode.addThreats(1000, 6U, budget);
    DcpaOdometry tracks;
    tracks.observe({0, 200000, {}, {20,0,0}, 0, true});
    tracks.observe({1, 100000, {0,0,15}, {20,0,0}, 0, true});
    EXPECT_FALSE(tracks.clear(episode, 0, 200000, 100000));
    tracks.observe({2, 199000, {0,0,20}, {20,0,-1}, 0, true});
    EXPECT_FALSE(tracks.clear(episode, 0, 200000, 100000));
    tracks.observe({2, 200000, {0,0,20}, {20,0,1}, 0, true});
    EXPECT_TRUE(tracks.clear(episode, 0, 200000, 100000));
    EXPECT_FALSE(tracks.clear(episode, 0, 200001, 100000)); // Stale peer 1.
    tracks.observe({1, 200002, {30,0,0}, {20,0,0}, 0, false});
    EXPECT_FALSE(tracks.clear(episode, 0, 200002, 100000));
    tracks.observe({1, 200003, {30,0,0}, {NAN,0,0}, 0, true});
    EXPECT_FALSE(tracks.clear(episode, 0, 200003, 100000));
}

TEST(ExecutionDcpa, ClosestApproachBetweenSamplesAndFrozenThreshold)
{
    estimation::PredictionMeanTrajectory own{}, peer{};
    for (auto & state : peer) state.p_n = 16.F;
    peer.front().p_n = -16.F;
    for (auto & state : peer) state.h = 10.F;
    DcpaTermination gate;
    DcpaTermination::Budgets budget{};
    budget[1] = 10.;
    gate.addThreats(500, 2U, budget);
    auto minimum = minimumExecutionSeparation(own, peer);
    EXPECT_DOUBLE_EQ(minimum, 10.);
    EXPECT_FALSE(gate.distanceClear(1, 700, 650, 100, minimum));
    for (auto & state : peer) state.h += .1F;
    minimum = minimumExecutionSeparation(own, peer);
    EXPECT_TRUE(gate.distanceClear(1, 700, 650, 100, minimum));
    EXPECT_FALSE(gate.distanceClear(2, 700, 650, 100, minimum));
    EXPECT_FALSE(gate.distanceClear(1, 700, 500, 300, minimum));
    EXPECT_FALSE(gate.distanceClear(1, 700, 550, 100, minimum));
    peer.back().h = NAN;
    EXPECT_FALSE(std::isfinite(minimumExecutionSeparation(own, peer)));
}

TEST(ExecutionDcpa, InwardTurnsFromParallelFlightChangeTheReleaseDecision)
{
    estimation::TrajectoryPredict model(estimation::PredictParams{});
    DcpaOdometrySample own{0, 200, {0.F, 0.F, -80.F}, {20.F, 0.F, 0.F},
                           0, true, {1.F, 0.F, 0.F, 0.F}};
    auto peer = own;
    peer.position[1] = 22.F;
    DcpaTermination gate;
    DcpaTermination::Budgets budget{};
    budget[1] = 10.;
    gate.addThreats(100, 2U, budget);
    EXPECT_TRUE(gate.pairClear(1, 200, 200, 100, {0.,22.,0.}, {0.,0.,0.}));
    estimation::PredictionMeanTrajectory a, b;
    ASSERT_TRUE(predictHeldPath(own, 200, {20.F, NAN, 0.F, 6.F}, 0.F, model, a));
    ASSERT_TRUE(predictHeldPath(peer, 200, {20.F, NAN, 0.F, -6.F}, 0.F, model, b));
    const auto minimum = minimumExecutionSeparation(a, b);
    EXPECT_NEAR(minimum, 0., .01);
    EXPECT_FALSE(gate.distanceClear(1, 200, 200, 100, minimum));
}

TEST(ExecutionDcpa, HoldsPublishedCommandAndUsesMeasuredAttitude)
{
    estimation::TrajectoryPredict model(estimation::PredictParams{});
    DcpaOdometrySample sample{0, 1000000, {30.F, 0.F, -100.F}, {20.F, 0.F, 0.F},
                              0, true, {1.F, 0.F, 0.F, 0.F}};
    estimation::PredictionMeanTrajectory straight, turning;
    const estimation::PredictInput level{20.F, NAN, 0.F, 0.F};
    ASSERT_TRUE(predictHeldPath(sample, 1050000, level, 0.F, model, straight));
    EXPECT_NEAR(straight.front().p_n, 31., 1.e-4);
    EXPECT_NEAR(straight.back().p_n, 121., .01);
    ASSERT_TRUE(predictHeldPath(sample, 1050000, {20.F, NAN, 0.F, 6.F}, 0.F, model, turning));
    EXPECT_GT(turning.back().p_e, 10.F);
    EXPECT_LT(turning.back().p_n, straight.back().p_n);
    sample.attitude_q = {std::cos(.15F), std::sin(.15F), 0.F, 0.F};
    ASSERT_TRUE(predictHeldPath(sample, 1050000, level, 0.F, model, turning));
    EXPECT_NEAR(turning.front().phi, .30F, 1.e-5);
    EXPECT_GT(turning.back().p_e, 0.F);
    EXPECT_FALSE(predictHeldPath(sample, 990000, level, 0.F, model, turning));
    sample.attitude_q = {};
    EXPECT_FALSE(predictHeldPath(sample, 1050000, level, 0.F, model, turning));
}
TEST(ExecutionCommandHistory, SelectsFreshPublicationAtOrBeforeFrame)
{
    ExecutionCommandHistory samples;
    samples.observe({95000, {20.F,NAN,0.F,-6.F}, -.4F, true});
    samples.observe({105000, {20.F,NAN,0.F,6.F}, .1F, true});
    const auto * p = samples.at(100000, 10000);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(p->stamp, 95000u);
    EXPECT_EQ(p->input.a_lat_cmd, -6.F);
    EXPECT_EQ(samples.at(100000, 4999), nullptr);
    EXPECT_EQ(samples.at(94000, 10000), nullptr);
    samples.observe({99000, {}, 0.F, false});
    EXPECT_EQ(samples.at(100000, 10000), nullptr);
    ASSERT_NE(samples.at(105000, 0), nullptr);
}

TEST(ExecutionCommandHistory, HandlesHeartbeatsReplacementAndBoundedReordering)
{
    ExecutionCommandHistory samples;
    for (unsigned i = 1; i <= 40; ++i) samples.observe({10*i, {}, 0.F, true});
    EXPECT_EQ(samples.at(80, 0), nullptr);
    ASSERT_NE(samples.at(90, 0), nullptr);
    samples.observe({50, {}, 0.F, true});
    samples.observe({375, {}, .75F, true});
    ASSERT_NE(samples.at(376, 1), nullptr);
    EXPECT_EQ(samples.at(376, 1)->roll_setpoint, .75F);
    samples.observe({375, {}, 0.F, false});
    EXPECT_EQ(samples.at(376, 10), nullptr);
    ASSERT_NE(samples.at(400, 0), nullptr);
}
}  // namespace collision_avoidance::selection
