#include <gtest/gtest.h>
#include <collision_avoidance/selection/CpaGuardReturn.hpp>
namespace collision_avoidance::selection {
using CPA=CpaGuardReturn;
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
