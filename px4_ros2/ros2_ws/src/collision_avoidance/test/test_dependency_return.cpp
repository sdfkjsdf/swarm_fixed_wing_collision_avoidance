#include <collision_avoidance/selection/DependencyReturn.hpp>
#include <gtest/gtest.h>

namespace collision_avoidance::selection {
namespace {
using Time = std::uint64_t;
using Views = std::array<DependencyPeer,5>;
DependencyReport fresh(Time t, unsigned id) {
    DependencyReport v{};
    v.active=true; v.activation_us=900; v.stamp_us=t; v.sequence=t;
    v.revision=10+id;
    return v;
}
struct ReturnOrder : testing::Test {
    DependencyReturn a, b;
    Views views{{{true,true,900,0,10},{true,true,900,0,11}}};
    DependencyReport x{}, y{};
    void tick(Time t, bool na=true, bool an=true, bool nn=true,
              unsigned error=0, Time revision=10) {
        x=fresh(t,0); y=fresh(t,1);
        x.revision=revision;
        x.faults=error;
        DependencyReturn::pair(x,1,nn,na,an);
        DependencyReturn::pair(y,0,nn,an,na);
        a.update(x,0,2,50,250,0,views);
        b.update(y,1,2,50,250,0,views);
        ASSERT_TRUE(b.receive(0,x));
        ASSERT_TRUE(a.receive(1,y));
    }
    void prepare() { for(Time t=1000;t<1250;t+=50) tick(t); }
};
TEST_F(ReturnOrder, EachOrderAndAllUnsafeCombinations) {
    for (int bits=0; bits<8; ++bits) {
        a.reset(); b.reset();
        const bool nn=bits&4, na=bits&2, an=bits&1;
        for(Time t=1000;t<=1250;t+=50) tick(t,na,an,nn);
        EXPECT_EQ(x.released,nn&&na);
        EXPECT_EQ(y.released,nn&&an);
    }
}
TEST_F(ReturnOrder, NoEarlyReleaseOrCooldownSubstitution) {
    prepare();
    EXPECT_FALSE(x.ready);
    tick(1250);
    EXPECT_TRUE(x.released);
    EXPECT_TRUE(y.released);
}
TEST_F(ReturnOrder, FirstMayGoButFollowerNeedsNominalPublication) {
    for(Time t=1000;t<=1250;t+=50) tick(t,true,false);
    ASSERT_TRUE(x.released);
    EXPECT_FALSE(y.released);
    views[0]={true,false,900,0,0};
    for(Time t=1300;t<=1600;t+=50) {
        x={}; x.stamp_us=t; x.activation_us=900;
        a.update(x,0,2,50,250,t<1600 ? 1240 : 1599,views);
        ASSERT_TRUE(b.receive(0,x));
        y=fresh(t,1);
        DependencyReturn::pair(y,0,true,true,false);
        b.update(y,1,2,50,250,0,views);
        EXPECT_EQ(y.released,t==1600);
    }
}
TEST_F(ReturnOrder, NewRiskOrInvalidStateWithdrawsPermissionAndDwell) {
    for (auto reason : {DependencyReturn::Risk,DependencyReturn::InvalidNominal,
                        DependencyReturn::InvalidExecution,DependencyReturn::InvalidPair}) {
        a.reset(); b.reset(); prepare();
        tick(1250,true,true,true,reason);
        EXPECT_FALSE(x.released);
        EXPECT_EQ(x.allow_peer_first,0U);
        tick(1300);
        EXPECT_FALSE(x.ready);
    }
}
TEST_F(ReturnOrder, MissingReportAndWrongEpisodeAreNotConsent) {
    for(Time t=1000;t<=1250;t+=50) {
        x=fresh(t,0);
        a.update(x,0,2,50,250,0,views);
    }
    ASSERT_TRUE(x.ready);
    EXPECT_FALSE(x.released);
    y=fresh(1250,1); y.allow_peer_first=1;
    y.seen_activation_us[0]=899; y.seen_revision[0]=10;
    ASSERT_TRUE(a.receive(1,y));
    EXPECT_FALSE(a.receive(1,y));
    x=fresh(1300,0); a.update(x,0,2,50,250,0,views);
    EXPECT_FALSE(x.released);
}
TEST_F(ReturnOrder, NewCommandAndUnmatchedPeerRevision) {
    prepare();
    tick(1250,true,true,true,0,18);
    EXPECT_FALSE(x.ready);
    EXPECT_FALSE(x.released);
    EXPECT_TRUE(x.unconfirmed & 2U);
}
TEST_F(ReturnOrder, StaleAndFutureEvidence) {
    prepare();
    y=fresh(1260,1); y.allow_peer_first=1;
    y.seen_activation_us[0]=900; y.seen_revision[0]=10;
    ASSERT_TRUE(a.receive(1,y));
    x=fresh(1250,0); a.update(x,0,2,50,250,0,views);
    EXPECT_FALSE(x.released);
    x=fresh(1361,0); a.update(x,0,2,50,250,0,views);
    EXPECT_FALSE(x.released);
    EXPECT_NE(x.unconfirmed,0U);
}
TEST_F(ReturnOrder, PairCycleDoesNotAssumeSimultaneousRelease) {
    std::array<DependencyReturn,3> nodes{};
    views[2]={true,true,900,0,12};
    for(Time t=1000;t<=1600;t+=50) {
        std::array<DependencyReport,3> reports{};
        for (unsigned i=0;i<3;++i) {
            auto &r=reports[i]; r=fresh(t,i);
            DependencyReturn::pair(r,(i+1)%3,true,false,true);
            DependencyReturn::pair(r,(i+2)%3,true,true,false);
            nodes[i].update(r,i,3,50,250,0,views);
            EXPECT_FALSE(r.released);
        }
        for (unsigned i=0;i<3;++i) for(unsigned j=0;j<3;++j)
            if(i!=j) ASSERT_TRUE(nodes[i].receive(j,reports[j]));
    }
}
TEST_F(ReturnOrder, OtherPairMayRemainBlocked) {
    views[2]={true,true,900,0,12};
    for(Time t=1000;t<=1250;t+=50) {
        for (unsigned j=1;j<=2;++j) {
            auto p=fresh(t,j);
            DependencyReturn::pair(p,3-j,false,false,false);
            DependencyReturn::pair(p,0,true,false,true);
            p.seen_activation_us[0]=900; p.seen_revision[0]=10;
            ASSERT_TRUE(a.receive(j,p));
        }
        x=fresh(t,0);
        for (unsigned j=1;j<=2;++j) DependencyReturn::pair(x,j,true,true,false);
        a.update(x,0,3,50,250,0,views);
    }
    EXPECT_TRUE(x.released);
}
} // namespace
} // namespace collision_avoidance::selection
