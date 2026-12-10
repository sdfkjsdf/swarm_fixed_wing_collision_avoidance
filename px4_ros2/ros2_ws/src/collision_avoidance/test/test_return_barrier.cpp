#include <collision_avoidance/selection/ReturnBarrier.hpp>
#include <gtest/gtest.h>

namespace collision_avoidance::selection {
namespace {
using Time = std::uint64_t;
struct Pair : testing::Test {
    ReturnBarrier a, b;
    std::array<ReturnView,5> views{{{true,true,true,900,0},{true,true,true,900,0}}};
    ReturnResult left{}, right{};
    ReturnResult step(ReturnBarrier &barrier, unsigned id, Time t, bool ok=true,
                      bool risk=false, Time revision=1, bool active=true) {
        return barrier.update(t,id,2,50,250,250,900,0,revision,active,ok,risk,views);
    }
    void exchange(Time t, bool right_ok=true) {
        left=step(a,0,t);
        right=step(b,1,t,right_ok);
        ASSERT_TRUE(a.receive(1,right.report));
        ASSERT_TRUE(b.receive(0,left.report));
    }
    void prepare() {
        for(Time t=1000;t<=1450;t+=50) exchange(t);
        ASSERT_EQ(left.report.target_us,1500U);
        ASSERT_EQ(right.report.target_us,1500U);
        ASSERT_FALSE(left.release);
    }
};
TEST_F(Pair, BothConfirmSameFutureWindow) {
    prepare();
    exchange(1500);
    EXPECT_TRUE(left.release);
    EXPECT_TRUE(right.release);
    EXPECT_EQ(left.report.participants,right.report.participants);
    EXPECT_TRUE(left.report.completed);
}
TEST_F(Pair, IncompletePeerDwellCannotAuthorizeOthers) {
    for(Time t=1000;t<=1450;t+=50) exchange(t,t!=1400);
    EXPECT_FALSE(right.report.safe);
    EXPECT_EQ(right.report.ready_us,0U);
    EXPECT_EQ(left.report.target_us,0U);
    EXPECT_FALSE(step(a,0,1500).release);
}
TEST_F(Pair, FreshRiskOverridesConfirmedPlan) {
    prepare();
    auto veto=step(b,1,1500,true,true);
    EXPECT_FALSE(veto.release);
    EXPECT_FALSE(veto.report.safe);
    EXPECT_EQ(veto.report.target_us,0U);
    ASSERT_TRUE(a.receive(1,veto.report));
    EXPECT_FALSE(step(a,0,1500).release);
}
TEST_F(Pair, RejectsReplaysAndDifferentRound) {
    prepare();
    auto p=right.report;
    EXPECT_FALSE(a.receive(1,p));
    ++p.sequence;
    p.stamp_us--;
    EXPECT_FALSE(a.receive(1,p));
    p.stamp_us++;
    p.participants[0]++;
    ASSERT_TRUE(a.receive(1,p));
    EXPECT_FALSE(step(a,0,1500).release);
}
TEST_F(Pair, CompletionVisibleToLaggingPeerOnlyWithinWindow) {
    prepare();
    auto v=step(a,0,1500);
    ASSERT_TRUE(v.release);
    v=step(a,0,1510,true,false,1,false);
    ASSERT_TRUE(v.report.completed);
    views[0].active=false;
    ASSERT_TRUE(b.receive(0,v.report));
    EXPECT_TRUE(step(b,1,1549).release);
    EXPECT_FALSE(step(a,0,1550,true,false,1,false).report.completed);
}
TEST_F(Pair, NewRevisionGapOrInvalidInputWithdrawsReadiness) {
    prepare();
    EXPECT_FALSE(step(a,0,1500,true,false,2).report.safe);
    EXPECT_FALSE(step(b,1,1551).report.safe);
    EXPECT_FALSE(step(a,0,1550,false).report.safe);
    EXPECT_FALSE(step(a,0,1549).report.safe);
}
TEST_F(Pair, StaleFutureOrMismatchedReportsCannotRelease) {
    prepare();
    auto p=right.report;
    p.stamp_us=1501; ++p.sequence;
    ASSERT_TRUE(a.receive(1,p));
    EXPECT_FALSE(step(a,0,1500).release);
    EXPECT_FALSE(step(a,0,1550).release);
    EXPECT_EQ(step(a,0,1602).report.target_us,0U);
    views[0].request_us=1450;
    EXPECT_FALSE(step(b,1,1500).release);
}
TEST_F(Pair, MissedWindowRequiresFreshFutureProposal) {
    prepare();
    auto v=step(a,0,1550);
    EXPECT_FALSE(v.release);
    EXPECT_EQ(v.report.target_us,1750U);
}
TEST_F(Pair, NoApprovalBySilenceOrMissingDecision) {
    for(Time t=1000;t<=1450;t+=50)
        EXPECT_EQ(step(a,0,t).report.target_us,0U);
    a.reset();
    prepare();
    views[1].valid=false;
    EXPECT_FALSE(step(a,0,1500).release);
    views[0].positive=false;
    EXPECT_FALSE(step(b,1,1500).release);
}
TEST_F(Pair, RecheckWithinWindowWhenCompletionArrivesAheadOfLocalState) {
    prepare();
    auto done=step(a,0,1501);
    ASSERT_TRUE(done.release);
    ASSERT_TRUE(b.receive(0,done.report));
    views[0].active=false;
    views[0].positive=false;
    auto pending=step(b,1,1500);
    EXPECT_FALSE(pending.release);
    EXPECT_EQ(pending.report.target_us,1500U);
    EXPECT_FALSE(b.needsRecheck(1500,50));
    EXPECT_TRUE(b.needsRecheck(1513,50));
    EXPECT_FALSE(b.needsRecheck(1550,50));
    views[0].positive=true;
    auto next=step(b,1,1513);
    EXPECT_TRUE(next.release);
    EXPECT_EQ(next.report.target_us,1500U);
    EXPECT_FALSE(b.needsRecheck(1515,50));
}
TEST_F(Pair, SplitTopicsCannotAuthorizeBeforeBothAgree) {
    prepare();
    auto done=step(a,0,1500);
    ASSERT_TRUE(done.release);
    ASSERT_TRUE(b.receive(0,done.report));
    EXPECT_FALSE(step(b,1,1501).release);
    views[0].active=false;
    EXPECT_TRUE(step(b,1,1513).release);
}
TEST_F(Pair, VetoDuringWindowCancelsEvenWhenPositiveReturns) {
    prepare();
    views[0].veto=true;
    EXPECT_FALSE(step(b,1,1500).release);
    views[0].veto=false;
    auto v=step(b,1,1513);
    EXPECT_FALSE(v.release);
    EXPECT_EQ(v.report.target_us,1750U);
}
TEST_F(Pair, MalformedCompletionCannotAuthorize) {
    prepare();
    auto p=right.report;
    p.sequence++;
    p.active=false;
    EXPECT_FALSE(a.receive(1,p));
    p.completed=true;
    EXPECT_FALSE(a.receive(1,p));
}
TEST(ReturnCohort, FourActiveOneNominalWithOneUnready) {
    std::array<ReturnBarrier,5> agents{};
    std::array<ReturnView,5> views{};
    std::array<ReturnResult,5> outputs{};
    for (unsigned i=0;i<5;++i)
        views[i]={true,i!=4,true,i!=4?900U:0U,0};
    for (Time t=1000;t<=1500;t+=50) {
        for (unsigned i=0;i<5;++i) {
            outputs[i]=agents[i].update(t,i,5,50,250,250,views[i].activation_us,0,1,
                i!=4,i!=2 || t>=1450,i==2 && t==1500,views);
            EXPECT_FALSE(outputs[i].release);
            EXPECT_EQ(outputs[i].report.target_us,0U);
        }
        for (unsigned i=0;i<5;++i)
            for (unsigned j=0;j<5;++j)
                if(i!=j) ASSERT_TRUE(agents[i].receive(j,outputs[j].report));
    }
    EXPECT_FALSE(outputs[2].report.safe);
    EXPECT_TRUE(outputs[4].report.safe);
}
} // namespace
} // namespace collision_avoidance::selection
