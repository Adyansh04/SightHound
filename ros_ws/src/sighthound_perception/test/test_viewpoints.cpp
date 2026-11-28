/**
 * @file test_viewpoints.cpp
 * @brief Stations round a ladder: where the candidates fall, the costmap checks, the stations per
 *        stance (with blocked sides and a wall), and the walking order.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/viewpoints.hpp"

namespace sighthound_perception
{
namespace
{

constexpr double kDeg = std::numbers::pi / 180.0;

const Footprint kStep{.x = 2.0, .y = 1.0, .length = 1.0, .width = 0.6, .yaw = 30.0 * kDeg};

double distanceTo(const Station & s, const Footprint & f)
{
    return std::hypot(s.x - f.x, s.y - f.y);
}

/// The candidates whose bearing (deg) is one of @p bearings_deg, near or top-in-view.
std::vector<Station> only(
    const std::vector<Station> & all, const std::vector<double> & bearings_deg, bool top_in_view)
{
    std::vector<Station> out;
    for (const Station & s : all)
    {
        for (const double b : bearings_deg)
        {
            const double off = std::remainder(s.bearing - (b * kDeg), 2.0 * std::numbers::pi);
            if (s.top_in_view == top_in_view && std::abs(off) < 1e-6)
            {
                out.push_back(s);
            }
        }
    }
    return out;
}

TEST(CandidateStations, NearTopInViewAndOuterRoundTheFootprint)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    ASSERT_EQ(all.size(), 24U);
    // Bearing 0, near: the long side's end (0.5 m) + 0.8 m gap + the camera's 0.39 m ahead.
    const Station & front = all[0];
    EXPECT_FALSE(front.top_in_view);
    EXPECT_NEAR(distanceTo(front, kStep), 1.69, 1e-6);
    EXPECT_NEAR(std::atan2(front.y - kStep.y, front.x - kStep.x), 30.0 * kDeg, 1e-6);
    EXPECT_NEAR(std::remainder(front.yaw - (-150.0 * kDeg), 2.0 * std::numbers::pi), 0.0, 1e-6);
    // Bearing 90, near: the side (0.3 m) + 1.19 m.
    EXPECT_NEAR(distanceTo(all[2], kStep), 1.49, 1e-6);
    // Top in view: (1.8 - 0.54) / tan(0.62) = 1.76 m from the edge, + 0.39 m.
    EXPECT_TRUE(all[8].top_in_view);
    EXPECT_NEAR(distanceTo(all[8], kStep), 0.5 + 1.758 + 0.39, 0.01);
    // Outer: a near view 0.4 m further back.
    EXPECT_FALSE(all[16].top_in_view);
    EXPECT_NEAR(distanceTo(all[16], kStep), 0.5 + 1.2 + 0.39, 1e-6);
}

TEST(CandidateStations, TopInViewStaysWithinTheStandoffLimits)
{
    const auto low = candidateStations(kStep, 0.6, ViewpointRule{});
    EXPECT_NEAR(distanceTo(low[8], kStep), 2.0, 1e-6);  // the 2 m minimum
    const auto tall = candidateStations(kStep, 6.0, ViewpointRule{});
    EXPECT_NEAR(distanceTo(tall[8], kStep), 6.0, 1e-6);  // the 6 m maximum
}

/// A 10 x 10 m costmap at 5 cm, free, with its corner at (-5, -5).
struct Grid
{
    std::vector<std::int8_t> cells = std::vector<std::int8_t>(std::size_t{40000}, 0);
    void set(double x, double y, std::int8_t cost)
    {
        const auto column = static_cast<std::size_t>((x + 5.0) / 0.05);
        const auto row = static_cast<std::size_t>((y + 5.0) / 0.05);
        cells.at((row * 200U) + column) = cost;
    }
    [[nodiscard]] CostGrid view() const
    {
        return {
            .origin_x = -5.0,
            .origin_y = -5.0,
            .resolution_m = 0.05,
            .width = 200,
            .height = 200,
            .data = cells};
    }
};

TEST(FreeFootprint, LethalCellsUnderTheTurnedFootprintOnlyAndUnknownWhenAllowed)
{
    Grid grid;
    Station station;
    station.yaw = 0.0;  // 1.4 m along x, 0.8 m across
    EXPECT_TRUE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, false));
    grid.set(0.6, 0.0, 100);  // under its front
    EXPECT_FALSE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, true));
    station.yaw = std::numbers::pi / 2.0;  // turned: the cell is beside it now
    EXPECT_TRUE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, true));
    grid.set(0.0, 0.3, 99);  // inscribed, not lethal: the robot may stand over it
    EXPECT_TRUE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, true));
    grid.set(0.0, -0.5, -1);
    EXPECT_FALSE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, false));
    EXPECT_TRUE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, true));
    station.x = 4.8;  // off the map's edge
    EXPECT_FALSE(freeFootprint(grid.view(), station, 1.4, 0.8, 99, true));
}

TEST(RoomToTurn, AnObstacleTheTurnSweepsBlocksItAndOneOutsideDoesNot)
{
    Grid grid;
    const Station station;  // at the origin, facing +x; 1.3 x 0.7 m padded, corners 0.74 m out
    EXPECT_TRUE(roomToTurn(grid.view(), station, 1.3, 0.7, 99, false));
    grid.set(0.0, 0.6, 100);  // beside the standing robot, under its front once it turns
    EXPECT_TRUE(freeFootprint(grid.view(), station, 1.3, 0.7, 99, false));
    EXPECT_FALSE(roomToTurn(grid.view(), station, 1.3, 0.7, 99, false));
    Grid outside;
    outside.set(0.0, 0.78, 100);  // past every corner's arc
    outside.set(-0.55, -0.55, 100);
    EXPECT_TRUE(roomToTurn(outside.view(), station, 1.3, 0.7, 99, false));
}

TEST(ChooseStations, WhereTheRobotCanTurnBeforeTheNearerBearing)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto rings = only(all, {0.0, 45.0}, false);
    std::vector<Station> free(rings.begin(), rings.begin() + 2);  // the near ring's 0 and 45 deg
    ASSERT_NEAR(free[0].bearing, 0.0, 1e-6);
    free[0].turns = false;
    const auto chosen = chooseStations(free, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 1U);  // 45 deg serves the front; nothing is left within 45 deg of 90
    EXPECT_NEAR(chosen[0].bearing, 45.0 * kDeg, 1e-6);
    free[1].turns = false;  // neither has room: the nearer bearing again
    EXPECT_NEAR(chooseStations(free, Stance::kUpright, 10)[0].bearing, 0.0, 1e-6);
}

TEST(ClearLine, BlockedByCostlyCellsNotByUnknownOnes)
{
    Grid grid;
    grid.set(0.0, 0.0, -1);
    EXPECT_TRUE(clearLine(grid.view(), {-1.0, 0.0}, {1.0, 0.0}, 98));
    grid.set(0.5, 0.0, 100);
    EXPECT_FALSE(clearLine(grid.view(), {-1.0, 0.0}, {1.0, 0.0}, 98));
    EXPECT_TRUE(clearLine(grid.view(), {-1.0, 1.0}, {1.0, 1.0}, 98));
    EXPECT_FALSE(clearLine(grid.view(), {0.0, 0.0}, {6.0, 0.0}, 98));
}

TEST(ViewClear, AColumnBetweenStationAndLadderBlocksIt)
{
    const Footprint ladder{.x = 0.0, .y = 0.0, .length = 1.0, .width = 0.6, .yaw = 0.0};
    const auto all = candidateStations(ladder, 1.8, ViewpointRule{});
    Grid grid;
    // The ladder itself (lethal) does not block: the line stops 0.5 m outside its edge.
    grid.set(0.4, 0.0, 100);
    EXPECT_TRUE(viewClear(grid.view(), ladder, all[0], 0.5, 98));
    grid.set(1.3, 0.0, 100);  // a column 0.8 m in front of it
    EXPECT_FALSE(viewClear(grid.view(), ladder, all[0], 0.5, 98));
    EXPECT_TRUE(viewClear(grid.view(), ladder, all[4], 0.5, 98));  // from behind
}

TEST(NearClear, AWallCloseByTheLadderOnTheSightLineNotItsOwnPoints)
{
    const Footprint ladder{.x = 0.0, .y = 0.0, .length = 1.0, .width = 0.6, .yaw = 0.0};
    const auto all = candidateStations(ladder, 1.8, ViewpointRule{});
    Grid grid;
    grid.set(0.6, 0.0, 99);  // inflation round the ladder, and its own points just outside its box
    grid.set(0.55, 0.0, 100);
    EXPECT_TRUE(nearClear(grid.view(), ladder, all[0], 0.5, 0.2));
    grid.set(0.85, 0.0, 100);  // a wall 0.35 m in front of it, inside the margin
    EXPECT_FALSE(nearClear(grid.view(), ladder, all[0], 0.5, 0.2));
    EXPECT_TRUE(nearClear(grid.view(), ladder, all[4], 0.5, 0.2));  // from behind
}

TEST(ChooseStations, ASightLinePastAWallOnlyWhereNoneElseServes)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto rings = only(all, {0.0, 45.0}, false);
    std::vector<Station> free(rings.begin(), rings.begin() + 2);  // the near ring's 0 and 45 deg
    free[0].near_clear = false;
    free[1].turns = false;  // room to turn counts after the sight line
    EXPECT_NEAR(chooseStations(free, Stance::kUpright, 10)[0].bearing, 45.0 * kDeg, 1e-6);
    free[1].near_clear = false;
    EXPECT_NEAR(chooseStations(free, Stance::kUpright, 10)[0].bearing, 0.0, 1e-6);
}

TEST(ChooseStations, UprightAllFreeFrontSideTopBackOtherSide)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto chosen = chooseStations(all, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 5U);
    const std::array<double, 5> bearings{0.0, 90.0, 0.0, 180.0, -90.0};
    for (std::size_t i = 0; i < chosen.size(); ++i)
    {
        EXPECT_NEAR(
            std::remainder(chosen[i].bearing - (bearings.at(i) * kDeg), 2.0 * std::numbers::pi),
            0.0,
            1e-6);
        EXPECT_EQ(chosen[i].top_in_view, i == 2);
    }
    EXPECT_EQ(
        chosen[0].postures,
        (std::vector<Posture>{Posture::kNeutral, Posture::kLookDown, Posture::kLookUp}));
    EXPECT_EQ(chosen[2].postures, std::vector<Posture>{Posture::kLookUp});
    EXPECT_EQ(chooseStations(all, Stance::kUpright, 3).size(), 3U);
    EXPECT_EQ(chooseStations(all, Stance::kUnknown, 10).size(), 5U);
}

TEST(ChooseStations, ABlockedFrontTakesTheNearestFreeBearing)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto free = only(all, {45.0, 90.0, 180.0, -90.0}, false);
    const auto chosen = chooseStations(free, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 4U);
    EXPECT_NEAR(chosen[0].bearing, 45.0 * kDeg, 1e-6);
    EXPECT_NEAR(chosen[1].bearing, 90.0 * kDeg, 1e-6);
}

TEST(ChooseStations, AgainstAWallOnlyTheFreeHalfRing)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto free = only(all, {135.0, 180.0, -135.0}, false);
    const auto chosen = chooseStations(free, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 3U);
    EXPECT_NEAR(chosen[0].bearing, 135.0 * kDeg, 1e-6);  // for the side at 90 deg
}

TEST(ChooseStations, LyingAlongItsLongSidesLookingDownThenItsEnds)
{
    const auto all = candidateStations(kStep, 0.2, ViewpointRule{});
    const auto chosen = chooseStations(all, Stance::kLying, 10);
    ASSERT_EQ(chosen.size(), 4U);
    EXPECT_NEAR(chosen[0].bearing, 90.0 * kDeg, 1e-6);
    EXPECT_NEAR(chosen[1].bearing, -90.0 * kDeg, 1e-6);
    EXPECT_NEAR(chosen[2].bearing, 0.0, 1e-6);
    EXPECT_NEAR(std::abs(chosen[3].bearing), 180.0 * kDeg, 1e-6);
    EXPECT_EQ(chosen[1].postures, (std::vector<Posture>{Posture::kNeutral, Posture::kLookDown}));
    EXPECT_EQ(chosen[2].postures, (std::vector<Posture>{Posture::kNeutral, Posture::kLookDown}));
    EXPECT_TRUE(chooseStations({}, Stance::kLying, 10).empty());
    // Both sides blocked (a wall, a timber pile): the ends still give views.
    const auto ends = only(all, {0.0, 180.0}, false);
    EXPECT_EQ(chooseStations(ends, Stance::kLying, 2).size(), 2U);
}

TEST(ChooseStations, ABlockedNearSpotTakesTheOuterRingAtItsBearing)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    std::vector<Station> free;
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        // The near side station (90 deg) blocked; its outer one and the 45 deg near one free.
        if (i != 2)
        {
            free.push_back(all[i]);
        }
    }
    const auto chosen = chooseStations(free, Stance::kUpright, 10);
    ASSERT_GE(chosen.size(), 2U);
    EXPECT_NEAR(chosen[1].bearing, 90.0 * kDeg, 1e-6);
    EXPECT_NEAR(distanceTo(chosen[1], kStep), 0.3 + 1.2 + 0.39, 1e-6);
}

TEST(ChooseStations, NumbersEachStationsView)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto chosen = chooseStations(all, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 5U);
    for (std::size_t i = 0; i < chosen.size(); ++i)
    {
        EXPECT_EQ(chosen[i].target, i);
        EXPECT_FALSE(chosen[i].alternate);
    }
}

TEST(FillStations, ACornerLadderGetsAThirdViewAsFarFromTheOthersAsIsFree)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    // Open to one side only: near and outer at 135 deg, the top ring at 135 and 180 deg.
    std::vector<Station> free = only(all, {135.0}, false);
    for (const Station & s : only(all, {135.0, 180.0}, true))
    {
        free.push_back(s);
    }
    const auto chosen = chooseStations(free, Stance::kUpright, 5);
    ASSERT_EQ(chosen.size(), 2U);  // the side and the back take 135 deg, near and outer
    const auto added = fillStations(free, chosen, Stance::kUpright, 5, FillRule{});
    ASSERT_EQ(added.size(), 1U);
    EXPECT_TRUE(added[0].fill);
    EXPECT_FALSE(added[0].one_viewpoint);
    EXPECT_NEAR(std::abs(added[0].bearing), std::numbers::pi, 1e-6);  // the farthest spot
    EXPECT_EQ(added[0].postures.size(), 3U);
    // Enough already: nothing added.
    EXPECT_TRUE(fillStations(free, chosen, Stance::kUpright, 2, FillRule{}).empty());
    EXPECT_TRUE(fillStations(all, chooseStations(all, Stance::kUpright, 5), Stance::kUpright, 5, {})
                    .empty());
}

TEST(FillStations, ALoneSpotTurnsEitherSide)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const std::vector<Station> free = only(all, {135.0}, false);
    const std::vector<Station> lone(free.begin(), free.begin() + 1);
    const auto chosen = chooseStations(lone, Stance::kUpright, 5);
    ASSERT_EQ(chosen.size(), 1U);
    const auto added = fillStations(lone, chosen, Stance::kUpright, 5, FillRule{});
    ASSERT_EQ(added.size(), 2U);
    for (const Station & s : added)
    {
        EXPECT_TRUE(s.one_viewpoint);
        EXPECT_NEAR(s.x, chosen[0].x, 1e-9);
        EXPECT_NEAR(
            std::abs(std::remainder(s.yaw - chosen[0].yaw, 2.0 * std::numbers::pi)), 0.3, 1e-9);
    }
    // Nothing free at all: nothing to fill.
    EXPECT_TRUE(fillStations({}, {}, Stance::kUpright, 5, FillRule{}).empty());
}

TEST(WhyMissed, NoWayInBeforeTakenBeforeBlockedAndTheSideItWouldShow)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    std::vector<Drop> drops(all.size(), Drop::kSpot);
    const std::vector<MissedTarget> missed{
        {.bearing_rad = std::numbers::pi, .top_in_view = false},
        {.bearing_rad = std::numbers::pi / 2.0, .top_in_view = false},
        {.bearing_rad = 0.0, .top_in_view = true}};
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        const double bearing = std::round(all[i].bearing / kDeg);
        if (!all[i].top_in_view && std::abs(bearing) == 180.0)
        {
            drops[i] = Drop::kWay;  // the back's window: a spot it cannot walk to
        }
        if (!all[i].top_in_view && bearing == 90.0)
        {
            drops[i] = Drop::kFree;  // the side's: free, but another view took it
        }
    }
    const auto why = whyMissed(missed, all, drops);
    ASSERT_EQ(why.size(), 3U);
    EXPECT_EQ(why[0], Miss::kNoWayIn);
    EXPECT_EQ(why[1], Miss::kTaken);
    EXPECT_EQ(why[2], Miss::kBlocked);
    EXPECT_EQ(nameOf(why[0]), "no way in");
    EXPECT_EQ(sideOf(std::numbers::pi), "back");
    EXPECT_EQ(sideOf(std::numbers::pi / 2.0), "left");
    EXPECT_EQ(sideOf(-std::numbers::pi / 2.0), "right");
    EXPECT_EQ(sideOf(0.3), "front");
}

TEST(AlternateStations, TheNextFreeCandidateForEachViewThatHasAStation)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    // Front free at 0 and 45 deg, the side at 90 alone.
    const auto free = only(all, {0.0, 45.0, 90.0}, false);
    const auto chosen = chooseStations(free, Stance::kUpright, 10);
    ASSERT_EQ(chosen.size(), 2U);  // front (0), side (90)
    const auto alternates = alternateStations(free, chosen, Stance::kUpright);
    // Each view's second choice is its own bearing from the outer ring.
    ASSERT_EQ(alternates.size(), 2U);
    EXPECT_TRUE(alternates[0].alternate);
    EXPECT_EQ(alternates[0].target, 0);
    EXPECT_NEAR(alternates[0].bearing, 0.0, 1e-6);
    EXPECT_NEAR(distanceTo(alternates[0], kStep), 0.5 + 1.2 + 0.39, 1e-6);
    EXPECT_EQ(alternates[0].postures, chosen[0].postures);
    EXPECT_EQ(alternates[1].target, 1);
    // Near spots only (the first three): 45 deg is the front's second choice, so not the side's.
    const std::vector<Station> near_only(free.begin(), free.begin() + 3);
    const auto near = alternateStations(
        near_only, chooseStations(near_only, Stance::kUpright, 10), Stance::kUpright);
    ASSERT_EQ(near.size(), 1U);
    EXPECT_NEAR(near[0].bearing, 45.0 * kDeg, 1e-6);
    EXPECT_TRUE(alternateStations(free, {}, Stance::kUpright).empty());
}

TEST(AlongLength, StationsEveryStepOutToTheEndsOfALyingLadder)
{
    const Footprint lying{.x = 1.0, .y = 2.0, .length = 3.0, .width = 0.5, .yaw = 0.0};
    const auto sides =
        chooseStations(candidateStations(lying, 0.2, ViewpointRule{}), Stance::kLying, 10);
    ASSERT_EQ(sides.size(), 4U);  // both sides and both ends
    const auto along = alongLength(sides, lying, 1.0);
    // 1 m either way of each side station: 4 more, square to the ladder like their sides.
    ASSERT_EQ(along.size(), 4U);
    for (const Station & s : along)
    {
        EXPECT_NEAR(std::abs(s.x - lying.x), 1.0, 1e-9);
        EXPECT_NEAR(s.along_m, s.x - lying.x, 1e-9);  // along +x, the ladder's long side
        EXPECT_NEAR(s.yaw, sides[s.target % 2].yaw, 1e-9);
        EXPECT_GE(s.target, 4);
        EXPECT_FALSE(s.alternate);
    }
    EXPECT_TRUE(alongLength(sides, lying, 0.0).empty());
    EXPECT_TRUE(alongLength(sides, lying, 2.0).empty());  // past its 1.5 m half length
}

TEST(ViewClearInFront, ALineSquareOntoTheLadderPart)
{
    const Footprint lying{.x = 0.0, .y = 0.0, .length = 3.0, .width = 0.5, .yaw = 0.0};
    Station s;
    s.x = 1.0;
    s.y = 1.5;
    Grid grid;
    EXPECT_TRUE(viewClearInFront(grid.view(), lying, s, 0.5, 98));
    grid.set(1.0, 0.9, 100);  // a box between the station and the ladder's part in front of it
    EXPECT_FALSE(viewClearInFront(grid.view(), lying, s, 0.5, 98));
    s.x = -1.0;  // the same box is not in front of this one
    EXPECT_TRUE(viewClearInFront(grid.view(), lying, s, 0.5, 98));
}

TEST(MissedTargets, NamesTheViewsLeftWithoutAStation)
{
    const auto all = candidateStations(kStep, 1.8, ViewpointRule{});
    const auto free = only(all, {135.0, 180.0, -135.0}, false);
    const auto missed =
        missedTargets(chooseStations(free, Stance::kUpright, 10), Stance::kUpright, 10);
    ASSERT_EQ(missed.size(), 2U);
    EXPECT_NEAR(missed[0].bearing_rad, 0.0, 1e-9);  // the front
    EXPECT_FALSE(missed[0].top_in_view);
    EXPECT_TRUE(missed[1].top_in_view);
    EXPECT_TRUE(
        missedTargets(chooseStations(all, Stance::kUpright, 10), Stance::kUpright, 10).empty());
    // Views beyond the stations asked for are not missed.
    EXPECT_TRUE(
        missedTargets(chooseStations(all, Stance::kUpright, 3), Stance::kUpright, 3).empty());
}

/// Stations on a 2 m ring round the origin at these angles (deg).
std::vector<Station> ring(const std::vector<double> & angles_deg)
{
    std::vector<Station> out;
    for (const double a : angles_deg)
    {
        Station station;
        station.x = 2.0 * std::cos(a * kDeg);
        station.y = 2.0 * std::sin(a * kDeg);
        out.push_back(station);
    }
    return out;
}

double angleOf(const Station & s)
{
    return std::round(std::atan2(s.y, s.x) / kDeg);
}

TEST(WalkingOrder, NearestFirstThenTheNearerWayRound)
{
    const auto ccw = walkingOrder(ring({180.0, 60.0, -90.0, 0.0}), {0.0, 0.0}, {3.0, 0.2});
    ASSERT_EQ(ccw.size(), 4U);
    EXPECT_EQ(angleOf(ccw[0]), 0.0);
    EXPECT_EQ(angleOf(ccw[1]), 60.0);
    EXPECT_EQ(angleOf(ccw[3]), -90.0);
    const auto cw = walkingOrder(ring({120.0, 180.0, -60.0, 0.0}), {0.0, 0.0}, {3.0, 0.2});
    EXPECT_EQ(angleOf(cw[0]), 0.0);
    EXPECT_EQ(angleOf(cw[1]), -60.0);
    EXPECT_EQ(angleOf(cw[3]), 120.0);
    EXPECT_EQ(walkingOrder(ring({90.0}), {0.0, 0.0}, {3.0, 0.0}).size(), 1U);
}

TEST(WalkingOrder, TheShortestWalkFirstWhenEveryStationHasOne)
{
    std::vector<Station> stations = ring({0.0, 90.0, 180.0, -90.0});
    // Nearest in a straight line is 0 deg; a wall between makes 90 deg the shortest walk.
    for (Station & s : stations)
    {
        s.walk_m = angleOf(s) == 90.0 ? 1.0 : 5.0;
    }
    EXPECT_EQ(angleOf(walkingOrder(stations, {0.0, 0.0}, {3.0, 0.2})[0]), 90.0);
    stations[2].walk_m = -1.0;  // one walk unknown: straight lines again
    EXPECT_EQ(angleOf(walkingOrder(stations, {0.0, 0.0}, {3.0, 0.2})[0]), 0.0);
}

/// Cell centres along x = @p x from y = -5 m to 5 m, 5 cm apart, except within [gap_from, gap_to).
void wall(Grid & grid, double x, std::int8_t cost, double gap_from = 9.0, double gap_to = 9.0)
{
    for (int k = 0; k < 200; ++k)
    {
        const double y = -4.975 + (0.05 * k);
        if (y < gap_from || y >= gap_to)
        {
            grid.set(x, y, cost);
        }
    }
}

TEST(ReachFrom, RoundAWallThroughItsGapAndNeverThroughIt)
{
    Grid grid;
    wall(grid, 0.0, 100, 3.0, 4.0);
    const Reach reach = reachFrom(grid.view(), {-2.0, 0.0}, 98, false, 0.5);
    EXPECT_NEAR(reach.to(-1.0, 0.0, 0.0), 1.0, 0.1);  // straight ahead, within two cells
    // Through the gap at y 3.5: about 2 x hypot(2, 3.5) = 8.1 m, never the 4 m straight line.
    EXPECT_GT(reach.to(2.0, 0.0, 0.0), 7.5);
    EXPECT_LT(reach.to(2.0, 0.0, 0.0), 8.6);
    EXPECT_LT(reach.to(9.0, 0.0, 0.0), 0.0);  // off the map
    wall(grid, 0.0, 100);
    const Reach closed = reachFrom(grid.view(), {-2.0, 0.0}, 98, false, 0.5);
    EXPECT_LT(closed.to(2.0, 0.0, 0.0), 0.0);
    EXPECT_GT(closed.to(-4.0, 4.0, 0.0), 0.0);
}

TEST(ReachFrom, LeavesTheInflationItStandsInButCrossesNoneOnTheWay)
{
    Grid grid;
    for (int k = -6; k <= 6; ++k)
    {
        for (int m = -6; m <= 6; ++m)
        {
            if (std::hypot(k, m) * 0.05 <= 0.3)
            {
                grid.set((k * 0.05) + 0.025, (m * 0.05) + 0.025, 99);  // inscribed round it
            }
        }
    }
    EXPECT_GT(reachFrom(grid.view(), {0.025, 0.025}, 98, false, 0.5).to(1.0, 0.0, 0.0), 0.0);
    EXPECT_LT(reachFrom(grid.view(), {0.025, 0.025}, 98, false, 0.1).to(1.0, 0.0, 0.0), 0.0);
    // A band of inscribed cells across the way: the robot's centre does not cross it.
    Grid band;
    wall(band, 1.0, 99);
    EXPECT_LT(reachFrom(band.view(), {0.0, 0.0}, 98, false, 0.5).to(2.0, 0.0, 0.0), 0.0);
    EXPECT_GT(reachFrom(band.view(), {0.0, 0.0}, 99, false, 0.5).to(2.0, 0.0, 0.0), 0.0);
}

TEST(ReachFrom, UnknownCellsOnlyWhenAllowedAndAStationWithinTheTolerance)
{
    Grid grid;
    wall(grid, 0.0, -1);
    EXPECT_LT(reachFrom(grid.view(), {-2.0, 0.0}, 98, false, 0.5).to(2.0, 0.0, 0.0), 0.0);
    EXPECT_GT(reachFrom(grid.view(), {-2.0, 0.0}, 98, true, 0.5).to(2.0, 0.0, 0.0), 0.0);
    Grid post;
    post.set(1.0, 0.0, 100);  // a station on an obstacle's cell: a cell 0.2 m away counts
    const Reach reach = reachFrom(post.view(), {-2.0, 0.0}, 98, false, 0.5);
    EXPECT_LT(reach.to(1.0, 0.0, 0.0), 0.0);
    EXPECT_GT(reach.to(1.0, 0.0, 0.2), 0.0);
}

TEST(LabelStations, CameraSquareInFrontOfTheLabelThenSwungThenFurtherBack)
{
    // A ladder along x round the origin; its label on the +x end, facing +x, 1 m up.
    const Footprint footprint{.x = 0.0, .y = 0.0, .length = 1.0, .width = 0.6, .yaw = 0.0};
    const LabelRule rule;  // camera 0.5 m from the label, 0.4 m ahead of the trunk's centre
    const auto stations = labelStations(footprint, {0.5, 0.0, 1.0}, {1.0, 0.0, 0.0}, rule);
    ASSERT_EQ(stations.size(), 6U);
    const Station & square = stations.front();
    EXPECT_NEAR(square.x, 1.4, 1e-9);  // 0.5 + 0.5 + 0.4
    EXPECT_NEAR(square.y, 0.0, 1e-9);
    EXPECT_NEAR(std::abs(square.yaw), std::numbers::pi, 1e-9);  // facing -x, the label
    EXPECT_NEAR(square.along_m, 0.5, 1e-9);
    EXPECT_NEAR(square.bearing, 0.0, 1e-9);
    EXPECT_TRUE(square.label);
    EXPECT_EQ(square.target, kLabelTarget);
    ASSERT_EQ(square.postures.size(), 2U);
    EXPECT_EQ(square.postures[0], Posture::kNeutral);
    EXPECT_EQ(square.postures[1], Posture::kLookUp);
    // Swung round the label, still 0.9 m from it and facing it.
    for (std::size_t i = 1; i < 3; ++i)
    {
        const Station & s = stations[i];
        EXPECT_NEAR(std::hypot(s.x - 0.5, s.y), 0.9, 1e-9);
        EXPECT_NEAR(
            std::remainder(std::atan2(0.0 - s.y, 0.5 - s.x) - s.yaw, 2.0 * std::numbers::pi),
            0.0,
            1e-9);
    }
    EXPECT_LT(stations[1].y * stations[2].y, 0.0);
    // Then the same, a step further back.
    EXPECT_NEAR(stations[3].x, 1.55, 1e-9);
}

TEST(LabelStations, LookDownAtALowLabel)
{
    // A fallen ladder's tag, 0.3 m up on a step facing +x: looked at nose down.
    const Footprint footprint{.x = 0.0, .y = 0.0, .length = 1.0, .width = 0.6, .yaw = 0.0};
    const auto stations = labelStations(footprint, {0.5, 0.0, 0.3}, {1.0, 0.0, 0.0}, LabelRule{});
    ASSERT_FALSE(stations.empty());
    ASSERT_EQ(stations.front().postures.size(), 2U);
    EXPECT_EQ(stations.front().postures[1], Posture::kLookDown);
}

TEST(LabelStations, NoneForAFaceLookingUpOrWithoutAGap)
{
    const Footprint footprint{.x = 0.0, .y = 0.0, .length = 1.0, .width = 0.6, .yaw = 0.0};
    EXPECT_TRUE(labelStations(footprint, {0.0, 0.0, 1.5}, {0.2, 0.0, 0.98}, LabelRule{}).empty());
    LabelRule off;
    off.gap_m = 0.0;
    EXPECT_TRUE(labelStations(footprint, {0.5, 0.0, 1.0}, {1.0, 0.0, 0.0}, off).empty());
}

}  // namespace
}  // namespace sighthound_perception
