#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <collision_avoidance/selection/ManeuverCombinationEvaluator.hpp>

namespace ce = collision_avoidance::estimation;
namespace cs = collision_avoidance::selection;

TEST(ManeuverCombinationEvaluator, SafeEndpointsDoNotImplySafeAsynchronousReturn)
{
    ce::TrajectoryPredict predictor(ce::PredictParams{});
    const auto candidates = ce::makeLevelTurnCandidateTable(20.0, 100.0);
    ce::TrajectoryIntentSender sender(predictor, candidates);
    ce::TrajectoryIntentReceiver receiver(predictor);
    ce::PredictStateCovariance covariance{};
    for (std::size_t k = 0; k < 7; ++k) covariance[k * 7 + k] = 0.01;
    std::array<ce::ReceivedTrajectoryIntent, 2> active, nominal;
    for (std::size_t aircraft = 0; aircraft < 2; ++aircraft) {
        ce::PredictState state{0.0, 40.0F * aircraft, 100.0, 20.0, 0.0, 0.0, 0.0};
        ce::TrajectoryIntentPacket packet;
        ASSERT_TRUE(sender.buildForSelectedCandidate(1'000'000, 0, state, covariance, packet));
        ASSERT_TRUE(receiver.receive(packet, active[aircraft]));
        ASSERT_TRUE(sender.buildForSelectedCandidate(1'000'000, 3, state, covariance, packet));
        ASSERT_TRUE(receiver.receive(packet, nominal[aircraft]));
    }
    cs::ManeuverCombinationEvaluator evaluator;
    cs::CombinationEvaluation both_active, both_nominal, mixed;
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, active[0], active[1], both_active));
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, nominal[0], nominal[1], both_nominal));
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, nominal[0], active[1], mixed));
    EXPECT_TRUE(both_active.feasible) << both_active.ad_m;
    EXPECT_TRUE(both_nominal.feasible) << both_nominal.ad_m;
    EXPECT_FALSE(mixed.feasible) << mixed.ad_m;
}

namespace
{

ce::ReceivedTrajectoryIntent linearIntent(
    std::uint64_t source_timestamp_us,
    std::uint8_t candidate_id,
    float north_0,
    float east_0,
    float altitude,
    float velocity_north,
    float velocity_east,
    float position_variance)
{
    ce::ReceivedTrajectoryIntent intent{};
    intent.source_timestamp_us = source_timestamp_us;
    intent.candidate_id = candidate_id;
    for (std::size_t index = 0; index < ce::kTrajectoryPointCount; ++index) {
        const float time_s =
            static_cast<float>(index * ce::kTrajectoryIntentStepSeconds);
        const ce::PredictState mean{
            north_0 + velocity_north * time_s,
            east_0 + velocity_east * time_s,
            altitude,
            std::hypot(velocity_north, velocity_east),
            std::atan2(velocity_east, velocity_north),
            0.0,
            0.0};
        intent.reconstructed_mean[index] = mean;
        intent.cone[index].time_offset_s = time_s;
        intent.cone[index].mean = mean;
        intent.cone[index].position_covariance_ned = {
            position_variance, 0.0, 0.0,
            0.0, position_variance, 0.0,
            0.0, 0.0, position_variance};
    }
    return intent;
}

cs::CandidateIntentSet parallelCandidates(
    std::uint64_t timestamp_us,
    const std::array<double, 3> & east_offsets,
    double variance = 0.0)
{
    cs::CandidateIntentSet candidates{};
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        candidates[index] = linearIntent(
            timestamp_us,
            static_cast<std::uint8_t>(index),
            0.0,
            east_offsets[index],
            100.0,
            10.0,
            0.0,
            variance);
    }
    return candidates;
}

cs::ExhaustiveCandidateIntentSet exhaustiveParallelCandidates(
    std::uint64_t timestamp_us,
    double base_east,
    double candidate_spacing_m)
{
    cs::ExhaustiveCandidateIntentSet candidates{};
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        candidates[index] = linearIntent(
            timestamp_us,
            static_cast<std::uint8_t>(index),
            0.0,
            base_east + candidate_spacing_m * static_cast<double>(index),
            100.0,
            10.0,
            0.0,
            0.0);
    }
    return candidates;
}

cs::CandidateIntentSet repeatedCandidates(
    const ce::ReceivedTrajectoryIntent & intent)
{
    cs::CandidateIntentSet candidates{};
    candidates.fill(intent);
    return candidates;
}

cs::ManeuverCombinationEvaluatorParams barrierParams()
{
    cs::ManeuverCombinationEvaluatorParams params;
    params.positive_margin_filter_enabled = true;
    params.positive_margin_gamma = 1.0;
    params.positive_margin_reference_m = 1.0;
    params.maximum_lateral_acceleration_mps2 = 10.0;
    params.ownship_half_wingspan_m = 0.0;
    params.threat_half_wingspan_m = 0.0;
    return params;
}

}  // namespace

TEST(PositiveMarginBarrierEvaluator, UsesNedLeftAndRightTurningCenters)
{
    constexpr std::uint64_t timestamp_us = 500'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 10.0, 0.0, 0.0);
    const auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 10.0, 100.0, 10.0, 0.0, 0.0);

    cs::PositiveMarginBarrierEvaluator evaluator(barrierParams());
    cs::BarrierDirectionEvaluation left;
    cs::BarrierDirectionEvaluation right;
    ASSERT_TRUE(evaluator.evaluateDirection(
        timestamp_us, ownship, threat, cs::BarrierDirection::Left, left));
    ASSERT_TRUE(evaluator.evaluateDirection(
        timestamp_us, ownship, threat, cs::BarrierDirection::Right, right));

    EXPECT_TRUE(left.admissible);
    EXPECT_FALSE(right.admissible);
    EXPECT_NEAR(left.minimum_clearance_m, 10.0, 1.0e-9);
    EXPECT_NEAR(right.minimum_clearance_m, -10.0, 1.0e-9);
    EXPECT_EQ(left.evaluated_interval_count, ce::kTrajectoryIntervalCount);
}

TEST(PositiveMarginBarrierEvaluator, RejectsIntermediateViolationEvenIfEndpointPasses)
{
    constexpr std::uint64_t timestamp_us = 600'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollPlus15),
        0.0, 0.0, 100.0, 10.0, 0.0, 0.0);
    auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 40.0, 100.0, 10.0, 0.0, 0.0);
    constexpr std::size_t violation_index = 20;
    threat.reconstructed_mean[violation_index].p_e = 10.0;
    threat.cone[violation_index].mean.p_e = 10.0;

    cs::PositiveMarginBarrierEvaluator evaluator(barrierParams());
    cs::BarrierDirectionEvaluation result;
    ASSERT_TRUE(evaluator.evaluateDirection(
        timestamp_us,
        ownship,
        threat,
        cs::BarrierDirection::Right,
        result));

    EXPECT_FALSE(result.admissible);
    EXPECT_LT(result.minimum_residual_m, 0.0);
    EXPECT_LT(result.first_violation_interval, violation_index + 1);
    EXPECT_NEAR(
        threat.cone.back().mean.p_e - ownship.cone.back().mean.p_e,
        40.0,
        1.0e-12);
}

TEST(PositiveMarginBarrierEvaluator, RejectsInvalidParametersAndTime)
{
    constexpr std::uint64_t timestamp_us = 700'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 0.0, 0.0, 0.0);
    const auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 20.0, 100.0, 0.0, 0.0, 0.0);

    cs::BarrierDirectionEvaluation result;
    std::array<cs::ManeuverCombinationEvaluatorParams, 5> invalid_params{};
    invalid_params.fill(barrierParams());
    invalid_params[0].positive_margin_gamma = 0.0;
    invalid_params[1].positive_margin_gamma = 1.01;
    invalid_params[2].positive_margin_reference_m = 0.0;
    invalid_params[3].maximum_lateral_acceleration_mps2 = 0.0;
    invalid_params[4].positive_margin_gamma =
        std::numeric_limits<double>::quiet_NaN();
    for (const auto & params : invalid_params) {
        cs::PositiveMarginBarrierEvaluator invalid_evaluator(params);
        EXPECT_FALSE(invalid_evaluator.evaluateDirection(
            timestamp_us,
            ownship,
            threat,
            cs::BarrierDirection::Left,
            result));
    }

    cs::PositiveMarginBarrierEvaluator evaluator(barrierParams());
    EXPECT_FALSE(evaluator.evaluateDirection(
        timestamp_us - 1,
        ownship,
        threat,
        cs::BarrierDirection::Left,
        result));
    EXPECT_EQ(result.validity, cs::CombinationValidity::FutureTimestamp);
}

TEST(PositiveMarginBarrierEvaluator, ReportsOnlyAlignedCommonIntervals)
{
    constexpr std::uint64_t ownship_timestamp_us = 1'000'000ULL;
    constexpr std::uint64_t evaluation_timestamp_us = 1'050'000ULL;
    const auto ownship = linearIntent(
        ownship_timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 0.0, 0.0, 0.0);
    const auto threat = linearIntent(
        evaluation_timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 20.0, 100.0, 0.0, 0.0, 0.0);

    cs::PositiveMarginBarrierEvaluator evaluator(barrierParams());
    cs::BarrierDirectionEvaluation result;
    ASSERT_TRUE(evaluator.evaluateDirection(
        evaluation_timestamp_us,
        ownship,
        threat,
        cs::BarrierDirection::Left,
        result));
    EXPECT_TRUE(result.admissible);
    EXPECT_EQ(result.evaluated_interval_count, 44U);
}

TEST(PositiveMarginBarrierEvaluator,
    TrajectoryPairUsesConeSupportAtEveryAlignedSample)
{
    constexpr std::uint64_t timestamp_us = 1'100'000ULL;
    auto params = barrierParams();
    params.positive_margin_gamma = 1.0;
    params.positive_margin_reference_m = 10.0;
    params.confidence_chi_squared = 7.814727903251179;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 10.0, 0.0, 1.0);
    auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 30.0, 100.0, 10.0, 0.0, 1.0);
    constexpr std::size_t violation_index = 20;
    threat.reconstructed_mean[violation_index].p_e = 12.0;
    threat.cone[violation_index].mean.p_e = 12.0;

    cs::PositiveMarginBarrierEvaluator evaluator(params);
    cs::TrajectoryBarrierEvaluation result;
    ASSERT_TRUE(evaluator.evaluateTrajectoryPair(
        timestamp_us, ownship, threat, result));

    const double expected_uncertainty = std::sqrt(
        params.confidence_chi_squared * 2.0);
    EXPECT_FALSE(result.admissible);
    EXPECT_EQ(result.minimum_clearance_sample, violation_index);
    EXPECT_NEAR(
        result.minimum_clearance_time_offset_s,
        violation_index * ce::kTrajectoryIntentStepSeconds,
        1.0e-12);
    EXPECT_NEAR(result.minimum_nominal_range_m, 12.0, 1.0e-12);
    EXPECT_NEAR(
        result.uncertainty_margin_at_minimum_m,
        expected_uncertainty,
        1.0e-12);
    EXPECT_NEAR(
        result.minimum_clearance_m,
        12.0 - expected_uncertainty,
        1.0e-12);
    EXPECT_LT(result.minimum_residual_m, 0.0);
}

TEST(ManeuverCombinationEvaluator,
    RobustConeFilterRejectsUnsafeTrajectoryWithoutChangingLegacyFilter)
{
    constexpr std::uint64_t timestamp_us = 1'200'000ULL;
    auto params = barrierParams();
    params.positive_margin_filter_enabled = false;
    params.robust_cone_filter_enabled = true;
    params.positive_margin_gamma = 1.0;
    params.positive_margin_reference_m = 10.0;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 10.0, 0.0, 1.0);
    auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 30.0, 100.0, 10.0, 0.0, 1.0);
    threat.reconstructed_mean[20].p_e = 12.0;
    threat.cone[20].mean.p_e = 12.0;

    cs::ManeuverCombinationEvaluator evaluator(params);
    cs::StaticCombinationEvaluation evaluation;
    EXPECT_FALSE(evaluator.evaluate(
        timestamp_us,
        repeatedCandidates(ownship),
        repeatedCandidates(threat),
        evaluation));
    for (const auto & combination : evaluation.combinations) {
        EXPECT_TRUE(combination.barrier_evaluated);
        EXPECT_FALSE(combination.barrier_admissible);
        EXPECT_EQ(
            combination.validity,
            cs::CombinationValidity::BarrierRejected);
        EXPECT_EQ(combination.evaluated_sample_count, 0U);
    }
}

TEST(ManeuverCombinationEvaluator, BarrierRejectsBeforeStaticAdEvaluation)
{
    constexpr std::uint64_t timestamp_us = 750'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollPlus15),
        0.0, 0.0, 100.0, 10.0, 0.0, 0.0);
    const auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 10.0, 100.0, 10.0, 0.0, 0.0);
    const auto ownship_candidates = repeatedCandidates(ownship);
    const auto threat_candidates = repeatedCandidates(threat);

    cs::ManeuverCombinationEvaluator evaluator(barrierParams());
    cs::StaticCombinationEvaluation evaluation;
    EXPECT_FALSE(evaluator.evaluate(
        timestamp_us, ownship_candidates, threat_candidates, evaluation));
    for (const auto & combination : evaluation.combinations) {
        EXPECT_TRUE(combination.barrier_evaluated);
        EXPECT_FALSE(combination.barrier_admissible);
        EXPECT_EQ(
            combination.validity,
            cs::CombinationValidity::BarrierRejected);
        EXPECT_EQ(combination.evaluated_sample_count, 0U);
        EXPECT_TRUE(std::isnan(combination.ad_m));
    }
}

TEST(JointManeuverCombinationEvaluator, DoesNotMixDirectionsAcrossThreats)
{
    constexpr std::uint64_t timestamp_us = 800'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 10.0, 0.0, 0.0);
    const auto east_threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 10.0, 100.0, 10.0, 0.0, 0.0);
    const auto west_threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, -10.0, 100.0, 10.0, 0.0, 0.0);

    cs::PositiveMarginBarrierEvaluator pair_evaluator(barrierParams());
    cs::BarrierDirectionEvaluation east_left;
    cs::BarrierDirectionEvaluation east_right;
    cs::BarrierDirectionEvaluation west_left;
    cs::BarrierDirectionEvaluation west_right;
    ASSERT_TRUE(pair_evaluator.evaluateDirection(
        timestamp_us, ownship, east_threat, cs::BarrierDirection::Left,
        east_left));
    ASSERT_TRUE(pair_evaluator.evaluateDirection(
        timestamp_us, ownship, east_threat, cs::BarrierDirection::Right,
        east_right));
    ASSERT_TRUE(pair_evaluator.evaluateDirection(
        timestamp_us, ownship, west_threat, cs::BarrierDirection::Left,
        west_left));
    ASSERT_TRUE(pair_evaluator.evaluateDirection(
        timestamp_us, ownship, west_threat, cs::BarrierDirection::Right,
        west_right));
    EXPECT_TRUE(east_left.admissible);
    EXPECT_FALSE(east_right.admissible);
    EXPECT_FALSE(west_left.admissible);
    EXPECT_TRUE(west_right.admissible);

    cs::MultiAircraftCandidateIntentSets candidate_sets{};
    candidate_sets[0] = repeatedCandidates(ownship);
    candidate_sets[1] = repeatedCandidates(east_threat);
    candidate_sets[2] = repeatedCandidates(west_threat);
    cs::JointManeuverCombinationEvaluator evaluator(barrierParams());
    cs::JointManeuverEvaluation evaluation;
    EXPECT_FALSE(evaluator.evaluate(
        timestamp_us, candidate_sets, 3U, evaluation));
    EXPECT_FALSE(evaluation.has_best);
    for (std::size_t index = 0; index < evaluation.combination_count; ++index) {
        EXPECT_TRUE(evaluation.combinations[index].barrier_evaluated);
        EXPECT_FALSE(evaluation.combinations[index].barrier_admissible);
        EXPECT_EQ(evaluation.combinations[index].evaluated_pair_count, 0U);
    }
}

TEST(JointManeuverCombinationEvaluator, KeepsBestUnsafeAdInsideBarrierSet)
{
    constexpr std::uint64_t timestamp_us = 900'000ULL;
    const auto ownship = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 0.0, 100.0, 0.0, 0.0, 0.0);
    const auto threat = linearIntent(
        timestamp_us,
        static_cast<std::uint8_t>(ce::ManeuverCandidateId::RollZero),
        0.0, 12.0, 100.0, 0.0, 0.0, 0.0);
    cs::MultiAircraftCandidateIntentSets candidate_sets{};
    candidate_sets[0] = repeatedCandidates(ownship);
    candidate_sets[1] = repeatedCandidates(threat);
    auto params = barrierParams();
    params.desired_separation_distance_m = 20.0;

    cs::JointManeuverCombinationEvaluator evaluator(params);
    cs::JointManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, candidate_sets, 2U, evaluation));
    const auto & best = evaluation.combinations[
        evaluation.best_combination_index];
    EXPECT_TRUE(best.barrier_admissible);
    EXPECT_FALSE(best.all_pairs_feasible);
    EXPECT_NEAR(best.minimum_ad_m, -8.0, 1.0e-12);
}

TEST(ManeuverCombinationEvaluator, EvaluatesAllNineAndKeepsWindowPmrValues)
{
    constexpr std::uint64_t timestamp_us = 1'000'000ULL;
    const auto ownship = parallelCandidates(timestamp_us, {0.0, 20.0, 40.0});
    const auto threat = parallelCandidates(timestamp_us, {5.0, 25.0, 60.0});

    cs::ManeuverCombinationEvaluatorParams params;
    params.desired_separation_distance_m = 10.0;
    params.confidence_chi_squared = 7.814727903251179;
    cs::ManeuverCombinationEvaluator evaluator(params);
    cs::StaticCombinationEvaluation evaluation;

    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, ownship, threat, evaluation));
    ASSERT_TRUE(evaluation.has_best);
    EXPECT_EQ(evaluation.best_combination_index, 2U);

    const auto & first = evaluation.combinations[0];
    EXPECT_EQ(first.validity, cs::CombinationValidity::Valid);
    EXPECT_EQ(first.evaluated_sample_count, ce::kTrajectoryPointCount);
    ASSERT_TRUE(first.pmr_windows[0].available);
    ASSERT_TRUE(first.pmr_windows[1].available);
    ASSERT_TRUE(first.pmr_windows[2].available);
    EXPECT_NEAR(first.pmr_windows[0].pmr_m, 5.0, 1.0e-12);
    EXPECT_NEAR(first.pmr_windows[1].pmr_m, 5.0, 1.0e-12);
    EXPECT_NEAR(first.pmr_windows[2].pmr_m, 5.0, 1.0e-12);
    EXPECT_NEAR(first.ad_m, -5.0, 1.0e-12);
    EXPECT_FALSE(first.feasible);
    EXPECT_FALSE(first.reciprocal_cost_defined);

    const auto & best = evaluation.combinations[2];
    EXPECT_TRUE(best.selected_best);
    EXPECT_NEAR(best.pmr_m, 60.0, 1.0e-12);
    EXPECT_NEAR(best.masd_m, 10.0, 1.0e-12);
    EXPECT_NEAR(best.ad_m, 50.0, 1.0e-12);
    EXPECT_TRUE(best.feasible);
    ASSERT_TRUE(best.reciprocal_cost_defined);
    EXPECT_NEAR(best.reciprocal_cost, 0.02, 1.0e-12);
}

TEST(ManeuverCombinationEvaluator, IncludesAircraftDsdAndRelativeUncertainty)
{
    constexpr std::uint64_t timestamp_us = 2'000'000ULL;
    const auto ownship = parallelCandidates(timestamp_us, {0.0, 0.0, 0.0}, 1.0);
    const auto threat = parallelCandidates(timestamp_us, {20.0, 20.0, 20.0}, 1.0);

    cs::ManeuverCombinationEvaluatorParams params;
    params.desired_separation_distance_m = 10.0;
    params.ownship_half_wingspan_m = 1.072;
    params.threat_half_wingspan_m = 1.072;
    cs::ManeuverCombinationEvaluator evaluator(params);
    cs::StaticCombinationEvaluation evaluation;

    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, ownship, threat, evaluation));
    const auto & row = evaluation.combinations[0];
    const double expected_uncertainty = std::sqrt(
        params.confidence_chi_squared * 2.0);
    EXPECT_NEAR(row.aircraft_size_margin_m, 2.144, 1.0e-12);
    EXPECT_NEAR(row.desired_separation_distance_m, 10.0, 1.0e-12);
    EXPECT_NEAR(row.uncertainty_margin_95_m, expected_uncertainty, 1.0e-12);
    EXPECT_NEAR(
        row.masd_m,
        2.144 + 10.0 + expected_uncertainty,
        1.0e-12);
    EXPECT_NEAR(row.ad_m, 20.0 - row.masd_m, 1.0e-12);
}

TEST(ManeuverCombinationEvaluator, AddsCommunicationMarginExactlyOnceToMasd)
{
    constexpr std::uint64_t timestamp_us = 2'500'000ULL;
    const auto ownship = parallelCandidates(
        timestamp_us, {0.0, 0.0, 0.0}, 1.0);
    const auto threat = parallelCandidates(
        timestamp_us, {20.0, 20.0, 20.0}, 1.0);

    cs::ManeuverCombinationEvaluatorParams baseline_params;
    baseline_params.desired_separation_distance_m = 10.0;
    cs::StaticCombinationEvaluation baseline;
    ASSERT_TRUE(cs::ManeuverCombinationEvaluator(baseline_params).evaluate(
        timestamp_us, ownship, threat, baseline));

    auto margin_params = baseline_params;
    margin_params.communication_delay_margin_m = 2.5;
    cs::StaticCombinationEvaluation with_margin;
    ASSERT_TRUE(cs::ManeuverCombinationEvaluator(margin_params).evaluate(
        timestamp_us, ownship, threat, with_margin));

    const auto & zero = baseline.combinations[0];
    const auto & bounded = with_margin.combinations[0];
    EXPECT_NEAR(zero.communication_delay_margin_m, 0.0, 1.0e-12);
    EXPECT_NEAR(bounded.communication_delay_margin_m, 2.5, 1.0e-12);
    EXPECT_NEAR(bounded.pmr_m, zero.pmr_m, 1.0e-12);
    EXPECT_NEAR(
        bounded.uncertainty_margin_95_m,
        zero.uncertainty_margin_95_m,
        1.0e-12);
    EXPECT_NEAR(bounded.masd_m, zero.masd_m + 2.5, 1.0e-12);
    EXPECT_NEAR(bounded.ad_m, zero.ad_m - 2.5, 1.0e-12);
}

TEST(ManeuverCombinationEvaluator, SelectsLargestAdWhenEveryCombinationIsUnsafe)
{
    constexpr std::uint64_t timestamp_us = 3'000'000ULL;
    const auto ownship = parallelCandidates(timestamp_us, {0.0, 1.0, 2.0});
    const auto threat = parallelCandidates(timestamp_us, {5.0, 6.0, 9.0});

    cs::ManeuverCombinationEvaluator evaluator;
    cs::StaticCombinationEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, ownship, threat, evaluation));

    ASSERT_TRUE(evaluation.has_best);
    const auto & best = evaluation.combinations[
        evaluation.best_combination_index];
    EXPECT_FALSE(best.feasible);
    EXPECT_FALSE(best.reciprocal_cost_defined);
    EXPECT_NEAR(best.pmr_m, 9.0, 1.0e-12);
    EXPECT_NEAR(best.ad_m, -1.0, 1.0e-12);
    EXPECT_TRUE(best.selected_best);
}

TEST(ManeuverCombinationEvaluator, AlignsValidDelayedTrajectoryToEvaluationTime)
{
    constexpr std::uint64_t ownship_timestamp_us = 1'000'000ULL;
    constexpr std::uint64_t threat_timestamp_us = 1'050'000ULL;
    constexpr std::uint64_t evaluation_timestamp_us = threat_timestamp_us;

    cs::CandidateIntentSet ownship{};
    cs::CandidateIntentSet threat{};
    for (std::size_t index = 0; index < ownship.size(); ++index) {
        ownship[index] = linearIntent(
            ownship_timestamp_us,
            static_cast<std::uint8_t>(index),
            0.0, 0.0, 100.0, 10.0, 0.0, 0.0);
        threat[index] = linearIntent(
            threat_timestamp_us,
            static_cast<std::uint8_t>(index),
            100.0, 0.0, 100.0, 0.0, 0.0, 0.0);
    }

    cs::ManeuverCombinationEvaluator evaluator;
    cs::StaticCombinationEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        evaluation_timestamp_us, ownship, threat, evaluation));

    const auto & row = evaluation.combinations[0];
    EXPECT_EQ(row.evaluated_sample_count, 45U);
    EXPECT_NEAR(row.pmr_time_offset_s, 4.4, 1.0e-12);
    EXPECT_NEAR(row.pmr_m, 55.5, 1.0e-9);
}

TEST(ManeuverCombinationEvaluator, RejectsFutureAndStaleStaticInputs)
{
    constexpr std::uint64_t evaluation_timestamp_us = 5'000'000ULL;
    const auto current = parallelCandidates(
        evaluation_timestamp_us, {0.0, 1.0, 2.0});
    const auto future = parallelCandidates(
        evaluation_timestamp_us + 1, {5.0, 6.0, 7.0});
    const auto stale = parallelCandidates(
        evaluation_timestamp_us - 3'000'001ULL, {5.0, 6.0, 7.0});

    cs::ManeuverCombinationEvaluator evaluator;
    cs::StaticCombinationEvaluation evaluation;
    EXPECT_FALSE(evaluator.evaluate(
        evaluation_timestamp_us, current, future, evaluation));
    EXPECT_EQ(
        evaluation.combinations[0].validity,
        cs::CombinationValidity::FutureTimestamp);

    EXPECT_FALSE(evaluator.evaluate(
        evaluation_timestamp_us, current, stale, evaluation));
    EXPECT_EQ(
        evaluation.combinations[0].validity,
        cs::CombinationValidity::StaleTimestamp);
}

TEST(ManeuverCombinationEvaluator, FormatsCompleteNineRowTable)
{
    constexpr std::uint64_t timestamp_us = 6'000'000ULL;
    const auto ownship = parallelCandidates(timestamp_us, {0.0, 20.0, 40.0});
    const auto threat = parallelCandidates(timestamp_us, {5.0, 25.0, 60.0});
    cs::ManeuverCombinationEvaluator evaluator;
    cs::StaticCombinationEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, ownship, threat, evaluation));

    const std::string table = cs::ManeuverCombinationEvaluator::formatTable(
        evaluation);
    EXPECT_NE(table.find("PMR1"), std::string::npos);
    EXPECT_NE(table.find("U95"), std::string::npos);
    EXPECT_NE(table.find("MASD"), std::string::npos);
    EXPECT_NE(table.find("YES"), std::string::npos);
    std::size_t row_count = 0;
    for (char value : table) {
        row_count += value == '\n' ? 1U : 0U;
    }
    EXPECT_EQ(row_count, 11U);
}

TEST(JointManeuverCombinationEvaluator, EvaluatesAllFiveAircraftCombinations)
{
    constexpr std::uint64_t timestamp_us = 7'000'000ULL;
    cs::MultiAircraftCandidateIntentSets candidate_sets{};
    for (std::size_t aircraft = 0;
         aircraft < cs::kMaximumSelectionAircraft; ++aircraft) {
        const double base_east = static_cast<double>(aircraft) * 100.0;
        candidate_sets[aircraft] = parallelCandidates(
            timestamp_us,
            {base_east, base_east + 5.0, base_east + 10.0});
    }

    cs::JointManeuverCombinationEvaluator evaluator;
    cs::JointManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us,
        candidate_sets,
        cs::kMaximumSelectionAircraft,
        evaluation));
    EXPECT_EQ(evaluation.aircraft_count, 5U);
    EXPECT_EQ(evaluation.combination_count, 243U);
    EXPECT_EQ(evaluation.evaluated_unique_pair_count, 90U);
    ASSERT_TRUE(evaluation.has_best);
    const auto & best = evaluation.combinations[
        evaluation.best_combination_index];
    EXPECT_TRUE(best.valid);
    EXPECT_TRUE(best.all_pairs_feasible);
    EXPECT_TRUE(best.selected_best);
    EXPECT_EQ(evaluation.valid_combination_count, 243U);
    EXPECT_GT(evaluation.safe_combination_count, 0U);
    EXPECT_GT(evaluation.maximum_minimum_ad_m, 0.0);
    EXPECT_EQ(best.evaluated_pair_count, 10U);
    EXPECT_GT(best.minimum_ad_m, 0.0);
    for (std::size_t aircraft = 0; aircraft < 5; ++aircraft) {
        EXPECT_LT(best.candidate_slots[aircraft], 3U);
    }
}

TEST(JointManeuverCombinationEvaluator, UsesPerAircraftV4CandidateCounts)
{
    constexpr std::uint64_t timestamp_us = 7'500'000ULL;
    cs::MultiAircraftCandidateIntentSets candidate_sets{};
    for (std::size_t aircraft = 0;
         aircraft < cs::kMaximumSelectionAircraft; ++aircraft) {
        const double base_east = static_cast<double>(aircraft) * 100.0;
        candidate_sets[aircraft] = parallelCandidates(
            timestamp_us,
            {base_east, base_east + 5.0, base_east + 10.0});
    }
    const std::array<std::size_t, cs::kMaximumSelectionAircraft>
        candidate_counts{1, 2, 3, 1, 2};

    cs::JointManeuverCombinationEvaluator evaluator;
    cs::JointManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us,
        candidate_sets,
        candidate_counts,
        cs::kMaximumSelectionAircraft,
        evaluation));
    EXPECT_EQ(evaluation.combination_count, 12U);
    EXPECT_EQ(evaluation.evaluated_unique_pair_count, 31U);
    for (std::size_t combination_index = 0;
         combination_index < evaluation.combination_count;
         ++combination_index) {
        for (std::size_t aircraft = 0;
             aircraft < cs::kMaximumSelectionAircraft; ++aircraft) {
            EXPECT_LT(
                evaluation.combinations[combination_index]
                    .candidate_slots[aircraft],
                candidate_counts[aircraft]);
        }
    }
}

TEST(JointManeuverCombinationEvaluator, SingleCandidateEvaluatesOnlyTenPairs)
{
    constexpr std::uint64_t timestamp_us = 7'600'000ULL;
    cs::MultiAircraftCandidateIntentSets sets{};
    std::array<std::size_t, cs::kMaximumSelectionAircraft> counts{};
    counts.fill(1U);
    for (std::size_t aircraft = 0; aircraft < sets.size(); ++aircraft) {
        sets[aircraft][0] = linearIntent(timestamp_us, 0,
            0.0, 100.0 * aircraft, 100.0, 10.0, 0.0, 0.0);
        // Slots 1 and 2 are deliberately invalid and must never be evaluated.
    }
    cs::JointManeuverEvaluation result;
    ASSERT_TRUE(cs::JointManeuverCombinationEvaluator{}.evaluate(
        timestamp_us, sets, counts, sets.size(), result));
    ASSERT_TRUE(result.has_best);
    EXPECT_EQ(result.combination_count, 1U);
    EXPECT_EQ(result.evaluated_unique_pair_count, 10U);
    const auto & best = result.combinations[result.best_combination_index];
    EXPECT_TRUE(best.all_pairs_feasible);
    EXPECT_EQ(best.evaluated_pair_count, 10U);
    double direct_cost = 0.0;
    double direct_min_ad = std::numeric_limits<double>::infinity();
    for (std::size_t first = 0; first < sets.size(); ++first) {
        for (std::size_t second = first + 1; second < sets.size(); ++second) {
            cs::CombinationEvaluation pair;
            ASSERT_TRUE(cs::ManeuverCombinationEvaluator{}.evaluatePair(
                timestamp_us, sets[first][0], sets[second][0], pair));
            direct_cost += pair.reciprocal_cost;
            direct_min_ad = std::min(direct_min_ad, pair.ad_m);
        }
    }
    EXPECT_DOUBLE_EQ(best.minimum_ad_m, direct_min_ad);
    EXPECT_DOUBLE_EQ(best.reciprocal_cost_sum, direct_cost);
}

TEST(JointManeuverCombinationEvaluator, MixedCountsKeepFixedCacheStrideAndScores)
{
    constexpr std::uint64_t timestamp_us = 7'700'000ULL;
    cs::MultiAircraftCandidateIntentSets sets{};
    for (std::size_t aircraft = 0; aircraft < sets.size(); ++aircraft) {
        const double base = 100.0 * aircraft;
        sets[aircraft] = parallelCandidates(timestamp_us,
            {base, base + 5.0, base + 10.0});
    }
    const std::array<std::size_t, cs::kMaximumSelectionAircraft> counts{1, 2, 3, 1, 2};
    for (int mode = 0; mode < 3; ++mode) {
        SCOPED_TRACE(mode);
        auto p = barrierParams();
        p.positive_margin_filter_enabled = mode == 1;
        p.robust_cone_filter_enabled = mode == 2;
        cs::JointManeuverCombinationEvaluator evaluator(p);
        cs::JointManeuverEvaluation full, reduced;
        ASSERT_TRUE(evaluator.evaluate(timestamp_us, sets, sets.size(), full));
        ASSERT_TRUE(evaluator.evaluate(timestamp_us, sets, counts, sets.size(), reduced));
        ASSERT_EQ(reduced.combination_count, 12U);
        for (std::size_t index = 0; index < reduced.combination_count; ++index) {
            const auto & actual = reduced.combinations[index];
            std::size_t full_index = 0;
            for (const auto slot : actual.candidate_slots) full_index = full_index * 3 + slot;
            const auto & expected = full.combinations[full_index];
            ASSERT_TRUE(expected.valid);
            EXPECT_EQ(actual.valid, expected.valid);
            EXPECT_EQ(actual.all_pairs_feasible, expected.all_pairs_feasible);
            EXPECT_EQ(actual.barrier_admissible, expected.barrier_admissible);
            EXPECT_EQ(actual.evaluated_pair_count, expected.evaluated_pair_count);
            EXPECT_DOUBLE_EQ(actual.minimum_ad_m, expected.minimum_ad_m);
            EXPECT_DOUBLE_EQ(actual.reciprocal_cost_sum, expected.reciprocal_cost_sum);
        }
    }
}

TEST(JointManeuverCombinationEvaluator, UsesMaximinFallbackWhenAllAreUnsafe)
{
    constexpr std::uint64_t timestamp_us = 8'000'000ULL;
    cs::MultiAircraftCandidateIntentSets candidate_sets{};
    for (std::size_t aircraft = 0;
         aircraft < cs::kMaximumSelectionAircraft; ++aircraft) {
        const double base_east = static_cast<double>(aircraft);
        candidate_sets[aircraft] = parallelCandidates(
            timestamp_us,
            {base_east, base_east + 1.0, base_east + 2.0});
    }

    cs::JointManeuverCombinationEvaluator evaluator;
    cs::JointManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, candidate_sets, 5, evaluation));
    const auto & best = evaluation.combinations[
        evaluation.best_combination_index];
    EXPECT_TRUE(best.valid);
    EXPECT_FALSE(best.all_pairs_feasible);
    EXPECT_LE(best.minimum_ad_m, 0.0);
    EXPECT_EQ(evaluation.valid_combination_count, 243U);
    EXPECT_EQ(evaluation.safe_combination_count, 0U);
    EXPECT_NEAR(
        evaluation.maximum_minimum_ad_m, best.minimum_ad_m, 1.0e-12);
    for (std::size_t index = 0;
         index < evaluation.combination_count; ++index) {
        const auto & combination = evaluation.combinations[index];
        if (combination.valid) {
            EXPECT_GE(best.minimum_ad_m, combination.minimum_ad_m - 1.0e-12);
        }
    }
}

TEST(ExhaustiveManeuverCombinationEvaluator, EvaluatesAllFortyNineTwoAircraftCombinations)
{
    constexpr std::uint64_t timestamp_us = 9'000'000ULL;
    cs::MultiAircraftExhaustiveCandidateIntentSets candidate_sets{};
    candidate_sets[0] = exhaustiveParallelCandidates(timestamp_us, 0.0, 1.0);
    candidate_sets[1] = exhaustiveParallelCandidates(timestamp_us, 100.0, 1.0);

    cs::ExhaustiveManeuverCombinationEvaluator evaluator;
    cs::ExhaustiveManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, candidate_sets, 2U, evaluation));
    EXPECT_EQ(evaluation.combination_count, 49U);
    EXPECT_EQ(evaluation.evaluated_unique_pair_count, 49U);
    EXPECT_EQ(evaluation.valid_combination_count, 49U);
    EXPECT_EQ(evaluation.safe_combination_count, 49U);
    EXPECT_NEAR(evaluation.maximum_minimum_ad_m, 96.0, 1.0e-12);
    EXPECT_EQ(evaluation.best_combination_index, 6U);
    ASSERT_TRUE(evaluation.has_best);
    EXPECT_EQ(evaluation.best_combination.candidate_slots[0], 0U);
    EXPECT_EQ(evaluation.best_combination.candidate_slots[1], 6U);
    EXPECT_NEAR(evaluation.best_combination.minimum_pmr_m, 106.0, 1.0e-12);
    EXPECT_NEAR(evaluation.best_combination.minimum_ad_m, 96.0, 1.0e-12);
}

TEST(ExhaustiveManeuverCombinationEvaluator,
    SelectionHasNoRejoinObjective)
{
    constexpr std::uint64_t timestamp_us = 9'500'000ULL;
    cs::MultiAircraftExhaustiveCandidateIntentSets candidate_sets{};
    candidate_sets[0] = exhaustiveParallelCandidates(timestamp_us, 0.0, 1.0);
    candidate_sets[1] = exhaustiveParallelCandidates(timestamp_us, 100.0, 1.0);
    const std::array<double, 7> accelerations{
        -10.0, -5.0, -2.0, 0.0, 2.0, 5.0, 10.0};
    for (std::size_t aircraft = 0; aircraft < 2; ++aircraft) {
        for (std::size_t candidate = 0; candidate < accelerations.size();
             ++candidate) {
            candidate_sets[aircraft][candidate].candidate_input.a_lat_cmd =
                accelerations[candidate];
        }
    }
    cs::ExhaustiveManeuverCombinationEvaluator evaluator;
    cs::ExhaustiveManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, candidate_sets, 2U, evaluation));
    ASSERT_TRUE(evaluation.best_combination.all_pairs_feasible);
    EXPECT_EQ(evaluation.best_combination.candidate_slots[0], 0U);
    EXPECT_EQ(evaluation.best_combination.candidate_slots[1], 6U);
    EXPECT_TRUE(std::isnan(evaluation.best_combination.nominal_rejoin_cost));
}

TEST(ExhaustiveManeuverCombinationEvaluator, EvaluatesAllFiveAircraftCombinations)
{
    constexpr std::uint64_t timestamp_us = 10'000'000ULL;
    cs::MultiAircraftExhaustiveCandidateIntentSets candidate_sets{};
    for (std::size_t aircraft = 0;
         aircraft < cs::kMaximumSelectionAircraft; ++aircraft) {
        candidate_sets[aircraft] = exhaustiveParallelCandidates(
            timestamp_us, static_cast<double>(aircraft) * 100.0, 1.0);
    }

    cs::ExhaustiveManeuverCombinationEvaluator evaluator;
    cs::ExhaustiveManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us,
        candidate_sets,
        cs::kMaximumSelectionAircraft,
        evaluation));
    EXPECT_EQ(evaluation.combination_count, 16'807U);
    EXPECT_EQ(evaluation.evaluated_unique_pair_count, 490U);
    EXPECT_EQ(evaluation.valid_combination_count, 16'807U);
    EXPECT_GT(evaluation.safe_combination_count, 0U);
    EXPECT_GT(evaluation.maximum_minimum_ad_m, 0.0);
    ASSERT_TRUE(evaluation.has_best);
    EXPECT_TRUE(evaluation.best_combination.valid);
    EXPECT_TRUE(evaluation.best_combination.all_pairs_feasible);
    EXPECT_EQ(evaluation.best_combination.evaluated_pair_count, 10U);
}

TEST(ExhaustiveManeuverCombinationEvaluator, FiltersBeforeSevenBySevenAdSearch)
{
    constexpr std::uint64_t timestamp_us = 11'000'000ULL;
    cs::MultiAircraftExhaustiveCandidateIntentSets candidate_sets{};
    candidate_sets[0] = exhaustiveParallelCandidates(timestamp_us, 0.0, 0.0);
    candidate_sets[1] = exhaustiveParallelCandidates(timestamp_us, 100.0, 0.0);

    cs::ExhaustiveManeuverCombinationEvaluator evaluator(barrierParams());
    cs::ExhaustiveManeuverEvaluation evaluation;
    ASSERT_TRUE(evaluator.evaluate(
        timestamp_us, candidate_sets, 2U, evaluation));
    EXPECT_EQ(evaluation.combination_count, 49U);
    EXPECT_EQ(evaluation.evaluated_unique_pair_count, 49U);
    EXPECT_TRUE(evaluation.best_combination.barrier_evaluated);
    EXPECT_TRUE(evaluation.best_combination.barrier_admissible);
    EXPECT_EQ(evaluation.best_combination.evaluated_pair_count, 1U);
}

TEST(ManeuverCombinationEvaluator, MinimumClearanceCanOccurAfterClosestRange)
{
    auto a = linearIntent(1'000'000, 0, 0, 0, 100, 20, 0, 0);
    auto b = linearIntent(1'000'000, 1, 0, 24, 100, 20, 0.25, 0);
    b.cone[44].position_covariance_ned[4] = 36.0F;
    cs::ManeuverCombinationEvaluatorParams params;
    cs::CombinationEvaluation closest, critical, reverse;
    ASSERT_TRUE(cs::ManeuverCombinationEvaluator(params).evaluatePair(
        1'000'000, a, b, closest));
    EXPECT_TRUE(closest.feasible);
    params.full_horizon_ad_enabled = true;
    cs::ManeuverCombinationEvaluator evaluator(params);
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, a, b, critical));
    EXPECT_DOUBLE_EQ(critical.pmr_m, 24.0);
    EXPECT_DOUBLE_EQ(critical.pmr_time_offset_s, 0.0);
    EXPECT_NEAR(critical.ad_time_offset_s, 4.4, 1.e-9);
    EXPECT_NEAR(critical.ad_range_m, 25.10, 1.e-5);
    EXPECT_NEAR(critical.ad_m, 25.10 - 10.0 - 6.0 * std::sqrt(params.confidence_chi_squared), 1.e-5);
    EXPECT_FALSE(critical.feasible);
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, b, a, reverse));
    EXPECT_DOUBLE_EQ(reverse.ad_m, critical.ad_m);
    // The final shared sample may also control the decision.
    b.cone[45].position_covariance_ned[4] = 49.0F;
    ASSERT_TRUE(evaluator.evaluatePair(1'000'000, a, b, critical));
    EXPECT_DOUBLE_EQ(critical.ad_time_offset_s, 4.5);
    EXPECT_EQ(critical.evaluated_sample_count, 46u);
}
