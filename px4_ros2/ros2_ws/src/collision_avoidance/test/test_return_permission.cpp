#include <gtest/gtest.h>
#include <collision_avoidance/selection/ReturnPermission.hpp>

using collision_avoidance::selection::ReturnMargins;
using collision_avoidance::selection::ReturnPermission;

namespace
{
constexpr std::uint64_t tick = 50'000;
constexpr std::uint64_t begin = 1'000'000;
const ReturnPermission::Episodes active{700'000,800'000,900'000,0,0};

TEST(ReturnPermission, SimultaneousRequestsCannotAuthorizeBothDirections)
{
    ReturnPermission a,b;
    auto ra=a.update(begin,active[0],0,tick,1U<<1,active);
    auto rb=b.update(begin,active[1],1,tick,1U<<0,active);
    a.receive(1,rb);
    b.receive(0,ra);
    ra=a.update(begin+tick,active[0],0,tick,1U<<1,active);
    rb=b.update(begin+tick,active[1],1,tick,1U<<0,active);
    EXPECT_EQ(ra.grantee,-1);
    EXPECT_EQ(rb.grantee,0);
    a.receive(1,rb);
    b.receive(0,ra);
    EXPECT_TRUE(a.granted(0,1,begin+2*tick,tick,active[0],active[1]));
    EXPECT_FALSE(b.granted(1,0,begin+2*tick,tick,active[1],active[0]));
    EXPECT_TRUE(b.holding(begin+2*tick));
}

TEST(ReturnPermission, GrantIsBoundToTheRequestBothEpisodesAndItsDeadline)
{
    ReturnPermission a,b;
    // The higher ID can also return first in a one-sided request.
    auto req=b.update(begin,active[1],1,tick,1U,active);
    a.receive(1,req);
    auto grant=a.update(begin+tick,active[0],0,tick,0,active);
    b.receive(0,grant);
    EXPECT_TRUE(b.granted(1,0,begin+2*tick,tick,active[1],active[0]));
    EXPECT_FALSE(b.granted(1,0,begin,tick,active[1],active[0]));
    EXPECT_FALSE(b.granted(1,0,begin+2*tick,tick,active[1]+1,active[0]));
    EXPECT_FALSE(b.granted(1,0,begin+2*tick,tick,active[1],active[0]+1));
    EXPECT_FALSE(b.granted(1,0,begin+4*tick,tick,active[1],active[0]));
    b.update(begin+2*tick,active[1],1,tick,0,active);
    b.update(begin+3*tick,active[1],1,tick,1U,active);
    b.receive(0,grant);
    EXPECT_FALSE(b.granted(1,0,begin+3*tick,tick,active[1],active[0]));
    EXPECT_TRUE(a.holding(grant.hold_until_us));
    EXPECT_FALSE(a.holding(grant.hold_until_us+1));
}

TEST(ReturnPermission, ProjectionCanOnlyUseACurrentGrantThroughItsCheckpoint)
{
    ReturnPermission requester;
    ReturnPermission donor;
    donor.receive(0, requester.update(begin, active[0], 0, tick, 1U << 1, active));
    const auto grant = donor.update(begin + tick, active[1], 1, tick, 0, active);
    requester.receive(1, grant);
    const auto now = begin + 2 * tick;
    const auto remaining = grant.hold_until_us - now;
    ASSERT_TRUE(requester.granted(0, 1, now, tick, active[0], active[1]));
    EXPECT_TRUE(requester.granted(0, 1, now, tick, active[0], active[1], remaining));
    EXPECT_FALSE(requester.granted(0, 1, now, tick, active[0], active[1], remaining + 1));
}

TEST(ReturnPermission, MultipleConflictingPeersEachRequireTheirOwnGrant)
{
    ReturnPermission a,b,c;
    const auto req=a.update(begin,active[0],0,tick,(1U<<1)|(1U<<2),active);
    b.receive(0,req);
    c.receive(0,req);
    a.receive(1,b.update(begin+tick,active[1],1,tick,0,active));
    EXPECT_TRUE(a.granted(0,1,begin+2*tick,tick,active[0],active[1]));
    EXPECT_FALSE(a.granted(0,2,begin+2*tick,tick,active[0],active[2]));
    a.receive(2,c.update(begin+tick,active[2],2,tick,0,active));
    EXPECT_TRUE(a.granted(0,2,begin+2*tick,tick,active[0],active[2]));
}

TEST(ReturnPermission, WaivesOnlyAnUnsafeConcurrentReturnWithSafeOperatingInput)
{
    ReturnMargins result;
    result.pair(1,-8.68,4.01,true,1.);
    EXPECT_EQ(result.needs,1U<<1);
    EXPECT_DOUBLE_EQ(result.minimum,4.01);
    EXPECT_DOUBLE_EQ(result.conditional[1],-8.68);
    result.pair(2,5.,.2,true,1.);
    EXPECT_DOUBLE_EQ(result.minimum,.2);
    EXPECT_EQ(result.needs,1U<<1);
    ReturnMargins baseline;
    baseline.pair(1,-8.68,4.01,false,1.);
    EXPECT_DOUBLE_EQ(baseline.minimum,-8.68);
    EXPECT_EQ(baseline.needs,0U);
}
}
