/**
 * @file test_ladder_fit.cpp
 * @brief The local fit on synthetic ladders: step ladders at many headings with the floor and a
 *        wall in view, a leaning ladder, long lying ones, two ladders side by side, a phantom, the
 *        filters, the mask-top height, picking the right mask, convergence and bad parameters.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{
namespace
{

constexpr double kDeg = std::numbers::pi / 180.0;

/// The value a test needs from an optional: an empty one fails the test (as an exception).
template <typename T>
T valueOf(const std::optional<T> & optional)
{
    if (!optional.has_value())
    {
        throw std::runtime_error("expected a value");
    }
    return *optional;
}

/// The localizer's stance rule: the shape rule, decided once two views added points.
StanceRule twoViews()
{
    StanceRule rule;
    rule.min_observations = 2;
    return rule;
}

Point3 at(double x, double y, double z)
{
    return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
}

/// Points on a rectangle in the plane through (cx, cy) along @p yaw, between two heights, its
/// across-axis tilted by @p lean_rad from vertical (a ladder's rails and rungs as a sheet).
void sheet(
    std::vector<Point3> & out,
    double cx,
    double cy,
    double yaw,
    double along_m,
    double h0,
    double h1,
    double lean_rad,
    double step_m,
    std::mt19937 & rng)
{
    std::normal_distribution<double> noise(0.0, 0.01);  // 1 cm, the RealSense at 1.5-2 m
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const auto rows = std::lround((h1 - h0) / step_m);
    const auto columns = std::lround(along_m / step_m);
    for (long i = 0; i <= rows; ++i)
    {
        const double h = h0 + (static_cast<double>(i) * step_m);
        const double out_m = h * std::tan(lean_rad);
        for (long j = 0; j <= columns; ++j)
        {
            const double a = (static_cast<double>(j) * step_m) - (along_m / 2.0);
            out.push_back(
                at(cx + (a * c) - (out_m * s) + noise(rng),
                   cy + (a * s) + (out_m * c) + noise(rng),
                   h + noise(rng)));
        }
    }
}

/// Points on a level rectangle at heights z0 to z1 (a ladder lying on the floor).
void flat(
    std::vector<Point3> & out,
    double cx,
    double cy,
    double yaw,
    double along_m,
    double across_m,
    double z0,
    double z1,
    std::mt19937 & rng)
{
    std::normal_distribution<double> noise(0.0, 0.01);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const auto levels = std::lround((z1 - z0) / 0.02);
    const auto columns = std::lround(along_m / 0.03);
    const auto rows = std::lround(across_m / 0.05);
    for (long k = 0; k <= levels; ++k)
    {
        const double z = z0 + (0.02 * static_cast<double>(k));
        for (long i = 0; i <= columns; ++i)
        {
            const double a = (0.03 * static_cast<double>(i)) - (along_m / 2.0);
            for (long j = 0; j <= rows; ++j)
            {
                const double b = (0.05 * static_cast<double>(j)) - (across_m / 2.0);
                out.push_back(
                    at(cx + (a * c) - (b * s) + noise(rng),
                       cy + (a * s) + (b * c) + noise(rng),
                       z + noise(rng)));
            }
        }
    }
}

/// A 1.8 m step ladder 0.6 m wide standing at (cx, cy), its legs spread 1.0 m along @p yaw.
std::vector<Point3> stepLadder(double cx, double cy, double yaw, std::mt19937 & rng)
{
    std::vector<Point3> points;
    std::normal_distribution<double> noise(0.0, 0.01);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    for (int i = 0; i <= 60; ++i)
    {
        const double h = 0.03 * i;
        for (const double foot : {0.5, -0.5})
        {
            const double along = foot * (1.0 - (h / 1.8));
            for (int j = 0; j <= 12; ++j)
            {
                const double across = (0.05 * j) - 0.3;
                points.push_back(
                    at(cx + (along * c) - (across * s) + noise(rng),
                       cy + (along * s) + (across * c) + noise(rng),
                       h + noise(rng)));
            }
        }
    }
    return points;
}

/// Floor seen through the rungs, and a wall 3 m behind the ladder as the robot sees it.
void clutter(std::vector<Point3> & points, const Point3 & sensor, double cx, double cy)
{
    const double dx = cx - sensor.x;
    const double dy = cy - sensor.y;
    const double d = std::hypot(dx, dy);
    points.reserve(points.size() + std::size_t{820});  // 41 x 10 of floor and of wall
    for (int i = -20; i <= 20; ++i)
    {
        for (int j = 0; j < 10; ++j)
        {
            const double across = 0.05 * i;
            points.push_back(
                at(cx + (dx / d * 0.1 * j) - (dy / d * across),
                   cy + (dy / d * 0.1 * j) + (dx / d * across),
                   0.01));
            points.push_back(
                at(cx + (dx / d * 3.0) - (dy / d * across),
                   cy + (dy / d * 3.0) + (dx / d * across),
                   0.2 * j));
        }
    }
}

/// The camera's mask-top ray at a ladder's top seen from @p sensor.
MaskTop topRay(const Point3 & sensor, double cx, double cy, double top_z)
{
    return {sensor, at(cx - sensor.x, cy - sensor.y, top_z - sensor.z), false};
}

double lineError(double a, double b)
{
    const double d = std::fmod(std::abs(a - b), std::numbers::pi);
    return std::min(d, std::numbers::pi - d);
}

TEST(FrontBand, DropsWhatIsSeenThroughTheLadderAndNonFinitePoints)
{
    std::vector<Point3> points;
    points.reserve(142);
    for (int i = 0; i < 100; ++i)
    {
        points.push_back(at(2.0, 0.01 * i, 1.0));  // the ladder at 2 m
    }
    for (int i = 0; i < 40; ++i)
    {
        points.push_back(at(6.0, 0.01 * i, 1.0));  // a wall at 6 m
    }
    points.push_back(at(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0));
    points.push_back(at(2.0, std::numeric_limits<double>::infinity(), 1.0));
    const auto kept = frontBand(points, at(0.0, 0.0, 1.0), FitParams{});
    EXPECT_EQ(kept.size(), 100U);
    EXPECT_TRUE(frontBand({}, {}, FitParams{}).empty());
}

TEST(TrimmedFootprint, FindsCentreSidesAndHeadingOfARectangle)
{
    std::vector<std::array<double, 2>> xy;
    const double yaw = 30.0 * kDeg;
    for (int i = 0; i <= 40; ++i)
    {
        for (int j = 0; j <= 20; ++j)
        {
            const double a = (1.0 * i / 40.0) - 0.5;
            const double b = (0.6 * j / 20.0) - 0.3;
            xy.push_back(
                {2.0 + (a * std::cos(yaw)) - (b * std::sin(yaw)),
                 1.0 + (a * std::sin(yaw)) + (b * std::cos(yaw))});
        }
    }
    const Footprint fp = valueOf(trimmedFootprint(xy, FitParams{}));
    EXPECT_NEAR(fp.x, 2.0, 0.02);  // 2 cm
    EXPECT_NEAR(fp.y, 1.0, 0.02);
    EXPECT_NEAR(fp.length, 1.0, 0.05);
    EXPECT_NEAR(fp.width, 0.6, 0.05);
    EXPECT_LT(lineError(fp.yaw, yaw), 3 * kDeg);
    EXPECT_FALSE(trimmedFootprint(std::span(xy).first(5), FitParams{}).has_value());
}

TEST(TopAboveFloor, CastsTheHighestUncutTopOntoTheCentre)
{
    // A camera at 0.55 m, 2 m from the centre, sees the top at 1.8 m.
    const MaskTop seen{at(0.0, 0.0, 0.55), at(2.0, 0.0, 1.25), false};
    const MaskTop cut{at(0.0, 0.0, 0.55), at(2.0, 0.0, 3.0), true};
    const MaskTop behind{at(0.0, 0.0, 0.55), at(-2.0, 0.0, 3.0), false};
    const MaskTop broken{
        at(0.0, 0.0, 0.55), at(2.0, 0.0, std::numeric_limits<double>::quiet_NaN()), false};
    const std::vector<MaskTop> tops{seen, cut, behind, broken};
    EXPECT_NEAR(valueOf(topAboveFloor(tops, {2.0, 0.0}, 0.0)), 1.8, 1e-3);  // 1 mm
    const std::vector<MaskTop> unusable{cut, behind, broken};
    EXPECT_FALSE(topAboveFloor(unusable, {2.0, 0.0}, 0.0).has_value());
}

/// A step ladder at each heading, seen from two stations 90 deg apart with clutter in view.
class StepLadderAtHeading : public ::testing::TestWithParam<double>
{};

TEST_P(StepLadderAtHeading, TwoViewsGiveItsFootprintHeightAndStance)
{
    std::mt19937 rng(7);
    const double yaw = GetParam() * kDeg;
    const double cx = 3.0;
    const double cy = -1.0;
    const Point3 front =
        at(cx - (2.0 * std::cos(yaw + 0.3)), cy - (2.0 * std::sin(yaw + 0.3)), 0.6);
    const Point3 side =
        at(cx - (2.0 * std::cos(yaw + 0.3 + (std::numbers::pi / 2.0))),
           cy - (2.0 * std::sin(yaw + 0.3 + (std::numbers::pi / 2.0))),
           0.6);
    // canopy's centre is off by 0.25 m.
    LadderFit fit(
        {.centre = {cx + 0.2, cy - 0.15}, .half_diagonal_m = 0.8}, FitParams{}, twoViews());
    for (const Point3 & sensor : {front, side})
    {
        std::vector<Point3> points = stepLadder(cx, cy, yaw, rng);
        clutter(points, sensor, cx, cy);
        const std::vector<SensorPoints> view{{sensor, points}};
        const std::vector<MaskTop> tops{topRay(sensor, cx, cy, 1.8)};
        ASSERT_TRUE(fit.addView(view, tops).has_value());
    }
    const LadderEstimate estimate = valueOf(fit.estimate());
    EXPECT_NEAR(estimate.footprint.x, cx, 0.05);  // 5 cm
    EXPECT_NEAR(estimate.footprint.y, cy, 0.05);
    EXPECT_NEAR(estimate.footprint.length, 1.0, 0.1);
    EXPECT_NEAR(estimate.footprint.width, 0.6, 0.1);
    EXPECT_LT(lineError(estimate.footprint.yaw, yaw), 5 * kDeg);
    EXPECT_NEAR(estimate.height_m, 1.8, 0.05);
    EXPECT_FALSE(estimate.height_is_lower_bound);
    EXPECT_EQ(estimate.stance.stance, Stance::kUpright);
    EXPECT_EQ(estimate.views, 2U);
    EXPECT_EQ(fit.flags(), 0);
}

INSTANTIATE_TEST_SUITE_P(
    Headings, StepLadderAtHeading, ::testing::Values(0.0, 30.0, 45.0, 60.0, 90.0, 135.0, -70.0));

TEST(LadderFit, StanceWaitsForTheSecondViewAndOnlyStationsThatAgreeConverge)
{
    std::mt19937 rng(3);
    const std::vector<Point3> ladder = stepLadder(2.0, 0.0, 0.0, rng);
    const Point3 front = at(0.0, 0.0, 0.6);
    const Point3 side = at(2.0, -2.0, 0.6);
    const std::vector<MaskTop> tops{topRay(front, 2.0, 0.0, 1.8)};
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    const LadderEstimate first = valueOf(fit.addView({{{front, ladder}}}, tops));
    EXPECT_EQ(first.stance.stance, Stance::kUnknown);
    EXPECT_FALSE(first.converged);
    // Another posture at the same station: the stance is decided, but nothing is confirmed.
    const LadderEstimate second = valueOf(fit.addView({{{front, ladder}}}, tops));
    EXPECT_EQ(second.stance.stance, Stance::kUpright);
    EXPECT_FALSE(second.converged);
    // The same fit from another station is one steady step; from a third, two: converged.
    EXPECT_FALSE(valueOf(fit.addView({{{side, ladder}}}, tops)).converged);
    EXPECT_TRUE(valueOf(fit.addView({{{at(4.0, 0.0, 0.6), ladder}}}, tops)).converged);
}

TEST(LadderFit, AViewWithoutPointsChangesNothingNotEvenConvergence)
{
    std::mt19937 rng(29);
    const Point3 sensor = at(0.0, 0.0, 0.6);
    const std::vector<SensorPoints> view{{sensor, stepLadder(2.0, 0.0, 0.0, rng)}};
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    const LadderEstimate first = valueOf(fit.addView(view, {}));
    const LadderEstimate empty = valueOf(fit.addView({}, {}));
    EXPECT_FALSE(empty.converged);
    EXPECT_EQ(empty.views, first.views);
    EXPECT_EQ(fit.attempts(), 2U);
}

TEST(LadderFit, LeaningLadderWithTheWallBehindIsUpright)
{
    std::mt19937 rng(5);
    // A 3 m ladder 0.45 m wide leaning 15 deg towards a wall along y = 0.8; its foot at y = 0.
    std::vector<Point3> points;
    sheet(points, 2.0, 0.0, 0.0, 0.45, 0.02, 1.4, 15.0 * kDeg, 0.03, rng);
    sheet(points, 2.0, 0.85, 0.0, 0.45, 0.0, 2.0, 0.0, 0.05, rng);  // the wall, between the rungs
    const Point3 sensor = at(2.0, -1.8, 0.6);
    const std::vector<SensorPoints> view{{sensor, points}};
    // The top, 2.9 m up and 0.78 m towards the wall, seen nose-up.
    const std::vector<MaskTop> tops{topRay(sensor, 2.0, 0.78, 2.9)};
    LadderFit fit({.centre = {2.0, 0.3}, .half_diagonal_m = 0.6}, FitParams{}, twoViews());
    fit.addView(view, tops);
    const LadderEstimate estimate = valueOf(fit.addView(view, tops));
    // From the foot to the wall: the box of a leaning ladder spans its lean.
    EXPECT_NEAR(estimate.footprint.x, 2.0, 0.05);
    EXPECT_NEAR(estimate.footprint.y, 0.4, 0.1);
    EXPECT_EQ(estimate.stance.stance, Stance::kUpright);
    // The top ray is read above the footprint's centre, short of a leaning ladder's top (2.6 m
    // for 2.9 m here; Phase 0 saw 0.5-0.8 m short from 1-2 m).
    EXPECT_GT(estimate.height_m, 2.5);
    EXPECT_LT(estimate.height_m, 2.95);
    EXPECT_EQ(fit.flags(), 0);
}

/// A lying ladder 3.5 m long seen from both sides, with canopy's box size for the gate or not.
LadderEstimate lyingLadder(double half_diagonal_m)
{
    std::mt19937 rng(9);
    std::vector<Point3> points;
    flat(points, 5.0, 0.0, 30.0 * kDeg, 3.5, 0.45, 0.06, 0.1, rng);
    LadderFit fit(
        {.centre = {5.1, 0.1}, .half_diagonal_m = half_diagonal_m}, FitParams{}, twoViews());
    const std::vector<SensorPoints> left{{at(4.0, 1.5, 0.6), points}};
    const std::vector<SensorPoints> right{{at(6.0, -1.5, 0.6), points}};
    fit.addView(left, {});
    return valueOf(fit.addView(right, {}));
}

TEST(LadderFit, LongLyingLadderIsLyingAndWholeWithCanopysBoxInTheGate)
{
    const LadderEstimate whole = lyingLadder(1.9);
    EXPECT_EQ(whole.stance.stance, Stance::kLying);
    EXPECT_NEAR(whole.footprint.length, 3.5, 0.1);
    EXPECT_LT(lineError(whole.footprint.yaw, 30.0 * kDeg), 3 * kDeg);
    EXPECT_TRUE(whole.height_is_lower_bound);
    // Without canopy's size the 1.3 m gate cuts its ends: still lying, but short.
    const LadderEstimate cut = lyingLadder(0.0);
    EXPECT_EQ(cut.stance.stance, Stance::kLying);
    EXPECT_LT(cut.footprint.length, 2.7);
}

TEST(LadderFit, AStepLadderOnItsSideIsNotTakenForTwo)
{
    std::mt19937 rng(23);
    // On its side, legs spread: 1.8 m along, 1.0 m across, 0.6 m high.
    std::vector<Point3> points;
    flat(points, 3.0, 0.0, 0.0, 1.8, 1.0, 0.06, 0.6, rng);
    LadderFit fit({.centre = {3.0, 0.1}, .half_diagonal_m = 1.0}, FitParams{}, twoViews());
    const std::vector<SensorPoints> left{{at(3.0, 2.0, 0.6), points}};
    const std::vector<SensorPoints> right{{at(3.0, -2.0, 0.6), points}};
    fit.addView(left, {});
    const LadderEstimate estimate = valueOf(fit.addView(right, {}));
    EXPECT_EQ(estimate.stance.stance, Stance::kLying);
    EXPECT_GT(estimate.footprint.width, 0.9);
    EXPECT_EQ(fit.flags(), 0);
}

TEST(LadderFit, PicksTheMaskOfThisLadderAmongOthers)
{
    std::mt19937 rng(11);
    const Point3 sensor = at(0.0, 0.0, 0.6);
    const std::vector<SensorPoints> candidates{
        {sensor, stepLadder(2.0, 2.5, 0.0, rng)},  // a neighbour 2.5 m away
        {sensor, {at(2.0, 0.0, 1.0)}},             // a speck at the ladder: too few points
        {sensor, stepLadder(2.1, 0.0, 0.3, rng)},  // this ladder
    };
    const LadderFit fit({.centre = {2.0, 0.2}}, FitParams{}, twoViews());
    EXPECT_EQ(fit.pick(candidates), std::optional<std::size_t>(2));
    EXPECT_FALSE(fit.pick(std::span(candidates).first(2)).has_value());
    EXPECT_FALSE(fit.pick({}).has_value());
}

TEST(LadderFit, NoMaskInTwoViewsIsNotConfirmed)
{
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    EXPECT_FALSE(fit.addView({}, {}).has_value());
    EXPECT_EQ(fit.flags(), 0);
    EXPECT_FALSE(fit.addView({}, {}).has_value());
    EXPECT_EQ(fit.flags(), kFlagNotConfirmed);
    EXPECT_EQ(fit.attempts(), 2U);
}

TEST(LadderFit, ASmallThingIsNotConfirmed)
{
    std::mt19937 rng(13);
    std::vector<Point3> points;
    sheet(points, 2.0, 0.0, 0.0, 0.3, 0.06, 0.3, 0.0, 0.02, rng);
    const std::vector<SensorPoints> view{{at(0.0, 0.0, 0.6), points}};
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    ASSERT_TRUE(fit.addView(view, {}).has_value());
    EXPECT_EQ(fit.flags(), kFlagNotConfirmed);
}

TEST(LadderFit, TwoStepLaddersSideBySideMayBeTwo)
{
    std::mt19937 rng(17);
    // Two step ladders 0.4 m apart across their width: one box 1.0 x 1.6 m, too squat to call.
    std::vector<Point3> points = stepLadder(3.0, -0.5, 0.0, rng);
    const std::vector<Point3> other = stepLadder(3.0, 0.5, 0.0, rng);
    points.insert(points.end(), other.begin(), other.end());
    const Point3 sensor = at(0.5, 0.0, 0.6);
    const std::vector<SensorPoints> view{{sensor, points}};
    const std::vector<MaskTop> tops{topRay(sensor, 3.0, 0.0, 1.8)};
    LadderFit fit({.centre = {3.0, 0.0}, .half_diagonal_m = 1.0}, FitParams{}, twoViews());
    fit.addView(view, tops);
    const LadderEstimate estimate = valueOf(fit.addView(view, tops));
    EXPECT_NEAR(estimate.footprint.width, 1.0, 0.1);
    EXPECT_EQ(estimate.stance.stance, Stance::kUnknown);
    EXPECT_EQ(fit.flags(), kFlagPossiblyTwo);
}

TEST(LadderFit, TopNeverSeenLeavesTheHeightALowerBound)
{
    std::mt19937 rng(19);
    // Only the lower 1.2 m is in view, and the mask touches the frame's top edge.
    std::vector<Point3> points;
    for (const Point3 & p : stepLadder(2.0, 0.0, 0.0, rng))
    {
        if (p.z < 1.2F)
        {
            points.push_back(p);
        }
    }
    const Point3 sensor = at(0.0, 0.0, 0.6);
    const std::vector<SensorPoints> view{{sensor, points}};
    MaskTop cut = topRay(sensor, 2.0, 0.0, 1.2);
    cut.cut_by_frame = true;
    const std::vector<MaskTop> tops{cut};
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    const LadderEstimate estimate = valueOf(fit.addView(view, tops));
    EXPECT_TRUE(estimate.height_is_lower_bound);
    EXPECT_NEAR(estimate.height_m, 1.2, 0.05);
}

TEST(LadderFit, TooFewPointsGivesNoEstimate)
{
    const std::vector<SensorPoints> view{{at(0.0, 0.0, 0.6), {at(2.0, 0.0, 1.0)}}};
    LadderFit fit({.centre = {2.0, 0.0}}, FitParams{}, twoViews());
    EXPECT_FALSE(fit.addView(view, {}).has_value());
}

TEST(FitParams, DefaultsPassAndOutOfRangeValuesThrow)
{
    EXPECT_NO_THROW(validate(FitParams{}));
    FitParams p;
    p.yaw_step_rad = 0.0;
    EXPECT_THROW(validate(p), std::invalid_argument);
    p = FitParams{};
    p.trim_percent = 50.0;
    EXPECT_THROW(validate(p), std::invalid_argument);
    p = FitParams{};
    p.front_band_percentile = 101.0;
    EXPECT_THROW(validate(p), std::invalid_argument);
    p = FitParams{};
    p.min_points = 2;
    EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(StretchAlong, TakesTheOtherBoxsReachAlongTheLengthNeverSideways)
{
    const Footprint fit{.x = 0.0, .y = 0.0, .length = 2.0, .width = 0.5, .yaw = 0.0};
    // An axis-aligned box 3 x 2 m round a point 0.2 m along: reaches 1.7 m ahead, 1.3 m behind.
    const Footprint wide = stretchAlong(fit, {.x = 0.2, .y = 0.0, .length = 3.0, .width = 2.0});
    EXPECT_NEAR(wide.length, 3.0, 1e-9);
    EXPECT_NEAR(wide.x, 0.2, 1e-9);
    EXPECT_NEAR(wide.y, 0.0, 1e-9);
    EXPECT_NEAR(wide.width, 0.5, 1e-9);  // its sides stay the fit's
    // A box across the fit reaches less far along it: nothing changes.
    const Footprint across = stretchAlong(
        fit, {.x = 0.0, .y = 0.0, .length = 3.0, .width = 1.0, .yaw = std::numbers::pi / 2.0});
    EXPECT_NEAR(across.length, 2.0, 1e-9);
    EXPECT_NEAR(across.x, 0.0, 1e-9);
    // A turned fit stretches along its own heading.
    const Footprint turned{
        .x = 1.0, .y = 1.0, .length = 2.0, .width = 0.4, .yaw = std::numbers::pi / 2.0};
    const Footprint up = stretchAlong(turned, {.x = 1.0, .y = 1.5, .length = 1.0, .width = 3.0});
    EXPECT_NEAR(up.length, 3.0, 1e-9);  // from y = 0 to y = 3, both ends past the fit's
    EXPECT_NEAR(up.x, 1.0, 1e-9);
    EXPECT_NEAR(up.y, 1.5, 1e-9);
}

}  // namespace
}  // namespace sighthound_perception
