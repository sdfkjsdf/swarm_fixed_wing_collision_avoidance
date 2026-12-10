#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <collision_avoidance/estimation/trajectory_prediction/TrajectoryUncertainty.hpp>

namespace ce = collision_avoidance::estimation;

TEST(TrajectoryUncertainty, InitializesAndPropagatesFullCovariance)
{
    ce::EstimatorTrajectoryBelief belief;
    belief.attitude_q = {1.0, 0.0, 0.0, 0.0};
    belief.velocity_ned = {15.0, 0.0, 0.0};
    belief.position_ned = {10.0, -5.0, -100.0};
    for (std::size_t index = 0; index < ce::kEstimatorBeliefDimension; ++index) {
        belief.covariance[index * ce::kEstimatorBeliefDimension + index] = 0.04;
    }
    // Preserve a real position/velocity cross-covariance through the transform.
    belief.covariance[3 * ce::kEstimatorBeliefDimension + 6] = 0.01;
    belief.covariance[6 * ce::kEstimatorBeliefDimension + 3] = 0.01;

    ce::TrajectoryUncertainty uncertainty;
    ce::PredictState initial_state;
    ce::PredictStateCovariance initial_covariance;
    ASSERT_TRUE(uncertainty.initializeFromEstimatorBelief(
        belief, initial_state, initial_covariance));
    EXPECT_NEAR(initial_state.p_n, 10.0, 1.0e-9);
    EXPECT_NEAR(initial_state.p_e, -5.0, 1.0e-9);
    EXPECT_NEAR(initial_state.h, 100.0, 1.0e-9);
    EXPECT_NEAR(initial_state.V, 15.0, 1.0e-9);
    EXPECT_NEAR(initial_covariance[0 * ce::kPredictStateDimension + 3], 0.01, 1.0e-5);

    ce::PredictParams predictor_params;
    ce::TrajectoryPredict predictor(predictor_params);
    ce::PredictionInputTrajectory inputs;
    inputs.fill(ce::PredictInput{15.0, 100.0, 0.0, 2.0});

    ce::TrajectoryCone cone;
    ASSERT_TRUE(uncertainty.propagate(
        predictor, initial_state, initial_covariance, inputs, 0.1, cone));
    EXPECT_NEAR(cone.front().time_offset_s, 0.0, 1.0e-12);
    EXPECT_NEAR(cone.back().time_offset_s, 4.5, 1.0e-12);
    EXPECT_TRUE(ce::TrajectoryUncertainty::covarianceIsFiniteAndPsd(
        cone.back().state_covariance));
    EXPECT_GT(cone.back().position_covariance_ned[0],
              cone.front().position_covariance_ned[0]);
}

TEST(TrajectoryUncertainty, RejectsNonFiniteBelief)
{
    ce::EstimatorTrajectoryBelief belief;
    belief.attitude_q = {1.0, 0.0, 0.0, 0.0};
    belief.velocity_ned = {
        std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    belief.position_ned = {0.0, 0.0, 0.0};

    ce::TrajectoryUncertainty uncertainty;
    ce::PredictState state;
    ce::PredictStateCovariance covariance;
    EXPECT_FALSE(uncertainty.initializeFromEstimatorBelief(belief, state, covariance));
}

TEST(TrajectoryUncertainty, HoldsCommandFilterFixedInFlightStateJacobian)
{
    ce::UncertaintyParams uncertainty_params;
    uncertainty_params.process_noise_diagonal.fill(0.0);
    ce::TrajectoryUncertainty uncertainty(uncertainty_params);
    ce::PredictParams params;
    ce::TrajectoryPredict predictor(params);
    ce::PredictState state{0,0,100,20,0,0,.1};
    state.phi_setpoint=.4;
    ce::PredictStateCovariance covariance{};
    covariance[48]=.0001;
    ce::PredictInput input{20,100,0,-5};
    ASSERT_TRUE(uncertainty.compensateFusionHorizonDelay(predictor,input,.1,state,covariance));
    // The discrete RK4 sensitivity for the unsaturated first-order roll loop.
    const double z = -.1 / params.tau_phi;
    const double gain = 1 + z * (1 + z / 2 * (1 + z / 3 * (1 + z / 4)));
    EXPECT_NEAR(covariance[48], .0001*gain*gain, 2e-9);
    EXPECT_FLOAT_EQ(state.phi_setpoint,.4F-params.phi_setpoint_rate_max*.1F);
}

TEST(TrajectoryUncertainty, ImplicitSeedIsConditionedOnTheUnperturbedMean)
{
    ce::TrajectoryUncertainty uncertainty;
    ce::TrajectoryPredict predictor(ce::PredictParams{});
    ce::PredictState implicit{0,0,100,20,0,0,.1};
    auto explicit_seed=implicit;
    explicit_seed.phi_setpoint=implicit.phi;
    ce::PredictStateCovariance a{}, b{};
    a[48]=b[48]=.0001;
    ce::PredictInput input{20,100,0,5};
    ASSERT_TRUE(uncertainty.compensateFusionHorizonDelay(predictor,input,.1,implicit,a));
    ASSERT_TRUE(uncertainty.compensateFusionHorizonDelay(predictor,input,.1,explicit_seed,b));
    for (std::size_t k=0;k<a.size();++k) EXPECT_DOUBLE_EQ(a[k],b[k]);
}

TEST(TrajectoryUncertainty, DenseCovarianceMatchesDirectQuadraticFormOverFullHorizon)
{
    // Independent scalar reference for the covariance multiplication. Keep
    // the slow four-loop expression here only, never on a runtime path.
    constexpr std::size_t n = ce::kPredictStateDimension;
    const auto as_array = [](const ce::PredictState & x) {
        return std::array<float, n>{x.p_n,x.p_e,x.h,x.V,x.psi,x.h_dot,x.phi};
    };
    ce::TrajectoryPredict predictor(ce::PredictParams{});
    for (double scale : {1e-4, 1.0, 100.0}) {
        for (float bank : {-50.0F, 0.0F, 50.0F}) {
            for (bool process_noise : {false, true}) {
                SCOPED_TRACE(::testing::Message() << scale << ',' << bank << ',' << process_noise);
                ce::UncertaintyParams params;
                if (!process_noise) params.process_noise_diagonal.fill(0.0);
                ce::TrajectoryUncertainty uncertainty(params);
                ce::PredictState state{10,-5,100,20,3.13,1.2,-bank*static_cast<float>(M_PI)/180.0F};
                state.phi_setpoint = -.5*state.phi;
                ce::PredictionInputTrajectory inputs;
                inputs.fill({22,103,-.4,9.80665F*std::tan(bank*static_cast<float>(M_PI)/180.0F)});
                ce::PredictionMeanTrajectory mean;
                predictor.predict(state,inputs[0],.1,mean);
                std::array<double, n*n> expected{};
                for (std::size_t r=0;r<n;++r) for (std::size_t c=0;c<n;++c)
                    expected[r*n+c] = scale*((r==c ? .04 : 0.0)
                        + .002*std::cos(double(r)-double(c)));
                ce::PredictStateCovariance initial;
                std::copy(expected.begin(), expected.end(), initial.begin());
                std::copy(initial.begin(), initial.end(), expected.begin());
                ce::TrajectoryCone actual;
                ASSERT_TRUE(uncertainty.propagateAlongMean(
                    predictor,mean,initial,inputs,.1,actual));
                for (std::size_t k=0;k<ce::kTrajectoryIntervalCount;++k) {
                    auto origin = mean[k];
                    auto u = inputs[k];
                    u.h_cmd -= origin.h;
                    origin.p_n = origin.p_e = origin.h = 0.0F;
                    const auto base = as_array(origin);
                    const auto next = as_array(predictor.stepRK4(origin,u,.1F));
                    std::array<double,n*n> a{};
                    a[0] = a[n+1] = 1;
                    for (std::size_t c=2;c<n;++c) {
                        auto x = base;
                        x[c] += params.finite_difference_step[c];
                        ce::PredictState perturbed{x[0],x[1],x[2],x[3],x[4],x[5],x[6]};
                        perturbed.phi_setpoint = std::isfinite(mean[k].phi_setpoint)
                            ? mean[k].phi_setpoint : mean[k].phi;
                        const auto step = as_array(predictor.stepRK4(perturbed,u,.1F));
                        for (std::size_t r=0;r<n;++r) {
                            double delta = step[r]-next[r];
                            if (r==4 || r==6) delta = std::remainder(delta, 2.0 * static_cast<float>(M_PI));
                            a[r*n+c] = delta/(x[c]-base[c]);
                        }
                    }
                    std::array<double, n*n> next_p{};
                    for (std::size_t r=0;r<n;++r) for (std::size_t c=0;c<n;++c)
                        for (std::size_t i=0;i<n;++i) for (std::size_t j=0;j<n;++j)
                            next_p[r*n+c] += a[r*n+i]*expected[i*n+j]*a[c*n+j];
                    for (std::size_t r=0;r<n;++r) {
                        next_p[r*n+r] = std::max<double>(params.covariance_diagonal_floor,
                            next_p[r*n+r]+params.process_noise_diagonal[r]*.1);
                        for (std::size_t c=r+1;c<n;++c)
                            next_p[r*n+c] = next_p[c*n+r] =
                                .5*(next_p[r*n+c]+next_p[c*n+r]);
                    }
                    expected = next_p;
                    ASSERT_TRUE(ce::TrajectoryUncertainty::covarianceIsFiniteAndPsd(
                        actual[k+1].state_covariance));
                    for (std::size_t i=0;i<n*n;++i) {
                        // Scale cross terms by the two standard deviations:
                        // an off-diagonal covariance can cross zero mid-turn.
                        const double scale_rc = std::sqrt(
                            expected[(i/n)*(n+1)] * expected[(i%n)*(n+1)]);
                        EXPECT_NEAR(actual[k+1].state_covariance[i], expected[i],
                            64*std::numeric_limits<float>::epsilon()*scale_rc);
                    }
                }
            }
        }
    }
}

TEST(TrajectoryUncertainty, DenseEstimatorCovarianceMatchesRectangularTransform)
{
    constexpr std::size_t n = ce::kPredictStateDimension;
    constexpr std::size_t m = ce::kEstimatorBeliefDimension;
    ce::EstimatorTrajectoryBelief belief;
    belief.attitude_q = {1,0,0,0};
    belief.velocity_ned = {15,0,0};
    belief.position_ned = {0,0,0};
    for (std::size_t r=0;r<m;++r) for (std::size_t c=0;c<m;++c)
        belief.covariance[r*m+c] = (r==c ? .04 : 0.0)
            + .002*std::cos(double(r)-double(c));
    ce::PredictState state;
    ce::PredictStateCovariance covariance;
    ASSERT_TRUE(ce::TrajectoryUncertainty{}.initializeFromEstimatorBelief(
        belief,state,covariance));
    // Independent double-precision evaluation of the estimator velocity probes.
    constexpr double dv = 1e-3;
    std::array<double,n*m> j{};
    j[0*m+6] = j[1*m+7] = 1;
    j[2*m+8] = -1;
    j[3*m+3] = 1;
    j[3*m+4] = j[3*m+5] = (std::sqrt(225+dv*dv)-15)/dv;
    j[4*m+4] = std::atan2(dv,15)/dv;
    j[5*m+5] = -1;
    j[6*m+0] = 1;
    for (std::size_t r=0;r<n;++r) for (std::size_t c=0;c<n;++c) {
        double expected = 0;
        for (std::size_t a=0;a<m;++a) for (std::size_t b=0;b<m;++b)
            expected += j[r*m+a]*belief.covariance[a*m+b]*j[c*m+b];
        EXPECT_NEAR(covariance[r*n+c],expected,1e-8);
    }
}

TEST(TrajectoryUncertainty, CovarianceIsIndependentOfWorldOrigin)
{
    ce::EstimatorTrajectoryBelief near{};
    near.attitude_q = {1, 0, 0, 0};
    near.velocity_ned = {19, 3, -1};
    for (std::size_t i = 0; i < ce::kEstimatorBeliefDimension; ++i) {
        near.covariance[i * ce::kEstimatorBeliefDimension + i] = 0.04F;
    }
    auto far = near;
    far.position_ned = {8192, -8192, -4096};
    ce::TrajectoryUncertainty uncertainty;
    ce::PredictParams params;
    params.b_h = 0.2F;
    ce::TrajectoryPredict predictor(params);
    ce::PredictState x, y;
    ce::PredictStateCovariance p, q;
    ASSERT_TRUE(uncertainty.initializeFromEstimatorBelief(near, x, p));
    ASSERT_TRUE(uncertainty.initializeFromEstimatorBelief(far, y, q));
    EXPECT_EQ(p, q);
    ce::PredictInput u{20, 8, 1, 5}, shifted = u;
    shifted.h_cmd += y.h;
    ASSERT_TRUE(uncertainty.compensateFusionHorizonDelay(predictor, u, .1F, x, p));
    ASSERT_TRUE(uncertainty.compensateFusionHorizonDelay(predictor, shifted, .1F, y, q));
    EXPECT_EQ(p, q);
}

TEST(TrajectoryUncertainty, PreservesCourseUncertaintyDuringHoverTransition)
{
    ce::EstimatorTrajectoryBelief belief{};
    belief.attitude_q = {1, 0, 0, 0};
    belief.velocity_ned = {.0011F, .00095F, -.0088F};
    const auto m = ce::kEstimatorBeliefDimension;
    belief.covariance[3*m + 3] = belief.covariance[4*m + 4] = .01F;
    ce::PredictState state;
    ce::PredictStateCovariance covariance;
    ASSERT_TRUE(ce::TrajectoryUncertainty{}.initializeFromEstimatorBelief(belief, state, covariance));

    const double n = belief.velocity_ned[0], e = belief.velocity_ned[1];
    constexpr double dv = .001;
    const double course = std::atan2(e, n);
    const double dn = (std::atan2(e, n + dv) - course) / dv;
    const double de = (std::atan2(e + dv, n) - course) / dv;
    const double variance = .01 * (dn*dn + de*de);
    EXPECT_NEAR(covariance[4*ce::kPredictStateDimension + 4], variance,
                8 * std::numeric_limits<float>::epsilon() * variance);
}
