#include <gtest/gtest.h>

#include <array>
#include <limits>

#include <collision_avoidance/coordinate/CommonNedTransform.hpp>

namespace cc = collision_avoidance::coordinate;

TEST(CommonNedTransform, ConvertsReferenceOffsetIntoCommonNedTranslation)
{
    const cc::CommonNedTransform transform({47.397742, 8.545594, 488.0});
    ASSERT_TRUE(transform.valid());

    std::array<double, 3> translation{};
    ASSERT_TRUE(transform.translationFrom(
        {47.397742, 8.545594, 488.83}, translation));
    EXPECT_NEAR(translation[0], 0.0, 1.0e-6);
    EXPECT_NEAR(translation[1], 0.0, 1.0e-6);
    EXPECT_NEAR(translation[2], -0.83, 1.0e-9);
}

TEST(CommonNedTransform, PreservesExpectedNorthEastAxisConvention)
{
    const cc::CommonNedTransform transform({47.397742, 8.545594, 488.0});
    std::array<double, 3> north_translation{};
    std::array<double, 3> east_translation{};
    ASSERT_TRUE(transform.translationFrom(
        {47.397752, 8.545594, 488.0}, north_translation));
    ASSERT_TRUE(transform.translationFrom(
        {47.397742, 8.545604, 488.0}, east_translation));
    EXPECT_GT(north_translation[0], 1.0);
    EXPECT_NEAR(north_translation[1], 0.0, 1.0e-6);
    EXPECT_GT(east_translation[1], 0.7);
    EXPECT_NEAR(east_translation[0], 0.0, 1.0e-6);
}

TEST(CommonNedTransform, RejectsInvalidReference)
{
    const cc::CommonNedTransform transform({47.397742, 8.545594, 488.0});
    std::array<double, 3> translation{};
    EXPECT_FALSE(transform.translationFrom({91.0, 8.0, 0.0}, translation));
}

TEST(CommonNedTransform, ReprojectsDistantPx4MapsAtAircraftPosition)
{
    // PROJ spherical AEQD (R=6371000), geographical sample 47.399 N, 8.548 E.
    const cc::CommonNedTransform transform({47.397742, 8.545594, 488.0});
    const cc::GeodeticReference local{47.432, 8.621, 489.25};
    constexpr double north = -3666.855208807;
    constexpr double east = -5494.461468840;
    std::array<double, 3> offset{};
    ASSERT_TRUE(transform.px4MapTranslationAt(local, north, east, offset));
    EXPECT_NEAR(north + offset[0], 139.886016463, 1.e-5);
    EXPECT_NEAR(east + offset[1], 181.091445219, 1.e-5);
    EXPECT_DOUBLE_EQ(offset[2], -1.25);
}

TEST(CommonNedTransform, Px4MapHandlesCoincidentOriginsAndRejectsInvalidPositions)
{
    const cc::GeodeticReference local{47.397742, 8.545594, 488.0};
    const cc::CommonNedTransform transform(local);
    std::array<double, 3> offset{};
    ASSERT_TRUE(transform.px4MapTranslationAt(local, 0, 0, offset));
    EXPECT_NEAR(offset[0], 0, 1.e-6);
    EXPECT_NEAR(offset[1], 0, 1.e-6);
    EXPECT_FALSE(transform.px4MapTranslationAt(local, std::numeric_limits<double>::quiet_NaN(), 0, offset));
    EXPECT_FALSE(transform.px4MapTranslationAt({0, 181, 0}, 0, 0, offset));
}
