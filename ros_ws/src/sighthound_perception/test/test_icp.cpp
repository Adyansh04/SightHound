/**
 * @file test_icp.cpp
 * @brief The ICP of the shape match on its own: how far it may move a model's height.
 */

#include <gtest/gtest.h>

#include <vector>

#include "sighthound_perception/icp.hpp"
#include "sighthound_perception/model_library.hpp"

namespace sighthound_perception
{
namespace
{

/// A flat board 1 x 1 m at z = 0, a point every 2 cm: a model with a surface to pull on.
LibraryModel board(const MatchParams & params)
{
    LibraryModel model;
    model.name = "board";
    for (int i = 0; i <= 50; ++i)
    {
        for (int j = 0; j <= 50; ++j)
        {
            model.points.push_back(
                {.x = 0.02F * static_cast<float>(i),
                 .y = 0.02F * static_cast<float>(j),
                 .z = 0.0F});
            model.normals.push_back({.x = 0.0F, .y = 0.0F, .z = 1.0F});
        }
    }
    model.grid = NearestGrid(model.points, params.voxel_m, params.reach_m);
    return model;
}

TEST(Icp, TheHeightStaysWithinTheShiftOfTheFloorHoweverManyRunsFollow)
{
    const MatchParams params;  // max_shift_z_m 0.1
    const LibraryModel model = board(params);
    // The same board seen 0.15 m higher: ICP pulls the model up, to the shift's limit.
    std::vector<Point3> seen;
    for (const Point3 & p : model.points)
    {
        seen.push_back({.x = p.x, .y = p.y, .z = 0.15F});
    }
    Pose pose;
    pose.anchor_z = 0.0;
    std::vector<Pair> pairs;
    refine(model, seen, pose, params.fine_steps, params, pairs);
    EXPECT_NEAR(pose.translation[2], 0.1, 1e-6);
    // A second run from the refined pose, as fitModel() makes, must not move the limit up.
    refine(model, seen, pose, params.fine_steps, params, pairs);
    EXPECT_LE(pose.translation[2], 0.1 + 1e-6);
}

TEST(Icp, StartsAreAnchoredAtTheirFloorAlignedHeight)
{
    const MatchParams params;
    const LibraryModel model = board(params);
    const auto poses = starts(
        model,
        Footprint{.x = 3.0, .y = 4.0, .length = 1.0, .width = 1.0, .yaw = 0.0},
        0.2,
        false,
        params);
    ASSERT_EQ(poses.size(), 4U);
    for (const Pose & pose : poses)
    {
        EXPECT_DOUBLE_EQ(pose.anchor_z, pose.translation[2]);
    }
}

}  // namespace
}  // namespace sighthound_perception
