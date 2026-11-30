/**
 * @file test_evidence.cpp
 * @brief The evidence store (names, numbering across restarts, sidecars, unsafe ids), the point
 *        at a pixel with depth, and the image index (sides, boxes, bands, frames left out).
 */

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <numbers>
#include <opencv2/core.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "sighthound_inspection/evidence.hpp"
#include "sighthound_inspection/image_index.hpp"

namespace sighthound_inspection
{
namespace
{

/// A fresh directory under the system's temporary one, removed with the fixture.
class EvidenceStoreTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        root_ =
            std::filesystem::temp_directory_path()
            / std::format(
                "evidence_test_{}", std::chrono::steady_clock::now().time_since_epoch().count());
    }
    void TearDown() override
    {
        std::filesystem::remove_all(root_);
    }
    [[nodiscard]] const std::filesystem::path & root() const
    {
        return root_;
    }

private:
    std::filesystem::path root_;
};

TEST(SafeId, LettersDigitsUnderscoreAndDashOnly)
{
    EXPECT_TRUE(safeId("L3"));
    EXPECT_TRUE(safeId("L3_a-1"));
    EXPECT_FALSE(safeId(""));
    EXPECT_FALSE(safeId("../L3"));
    EXPECT_FALSE(safeId("L3/x"));
    EXPECT_FALSE(safeId("L 3"));
}

TEST_F(EvidenceStoreTest, SavesFramesAndSidecarsNumberedOnAcrossRestarts)
{
    const std::vector<std::uint8_t> jpeg{0xFF, 0xD8, 0xFF, 0xD9};
    {
        EvidenceStore store(root());
        EXPECT_EQ(store.save("L3", jpeg, {{"camera", "front_optical"}}), "L3-001");
        EXPECT_EQ(store.save("L3", jpeg, {}), "L3-002");
        EXPECT_EQ(store.save("L4", jpeg, {}), "L4-001");
    }
    EXPECT_TRUE(std::filesystem::exists(root() / "L3" / "002.jpg"));
    EXPECT_EQ(std::filesystem::file_size(root() / "L3" / "001.jpg"), jpeg.size());
    std::ifstream sidecar(root() / "L3" / "001.json");
    const nlohmann::json read = nlohmann::json::parse(sidecar);
    EXPECT_EQ(read.at("id"), "L3-001");
    EXPECT_EQ(read.at("camera"), "front_optical");
    EvidenceStore again(root());
    EXPECT_EQ(again.save("L3", jpeg, {}), "L3-003");
    EXPECT_THROW(static_cast<void>(again.save("../L3", jpeg, {})), std::invalid_argument);
}

TEST(PointAt, BackProjectsTheMedianDepthAndSkipsHoles)
{
    cv::Mat depth(80, 100, CV_32FC1, cv::Scalar(2.0F));
    const auto point = pointAt(depth, 100.0, 100.0, 50.0, 40.0, {60.0F, 50.0F}, 2);
    ASSERT_TRUE(point.has_value());
    const std::array<double, 3> found = point.value_or(std::array<double, 3>{});
    const std::array<double, 3> expected{0.2, 0.2, 2.0};
    for (std::size_t i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(found.at(i), expected.at(i), 1e-6);  // 1 micron
    }
    depth(cv::Rect(55, 45, 10, 10)).setTo(0.0F);
    depth.at<float>(50, 64) = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(pointAt(depth, 100.0, 100.0, 50.0, 40.0, {60.0F, 50.0F}, 2).has_value());
    EXPECT_TRUE(pointAt(depth, 100.0, 100.0, 50.0, 40.0, {60.0F, 50.0F}, 6).has_value());
    EXPECT_FALSE(pointAt(cv::Mat(), 100.0, 100.0, 50.0, 40.0, {1.0F, 1.0F}, 2).has_value());
}

/// A 2 m ladder at the origin, its long side along x.
LadderBox ladderAtOrigin()
{
    return {
        .centre_m = {0.0, 0.0, 1.0},
        .yaw_rad = 0.0,
        .size_m = {1.0, 0.6, 2.0},
        .flags = {},
        .gaps = {}};
}

/// A 640 x 480 camera at (x, 0, 1) in the map looking along +x (optical z), as a sidecar holds it.
nlohmann::json lookingAlongX(double x_m)
{
    // The optical frame's x is the map's -y and its y the map's -z.
    return {{"position", {x_m, 0.0, 1.0}}, {"orientation_xyzw", {-0.5, 0.5, -0.5, 0.5}}};
}

nlohmann::json intrinsics()
{
    return {
        {"fx", 500.0},
        {"fy", 500.0},
        {"cx", 320.0},
        {"cy", 240.0},
        {"width", 640},
        {"height", 480}};
}

TEST(IndexStale, ShiftsResizesAndTurnsPastTheLimitsButNotAHalfTurn)
{
    const LadderBox box{.centre_m = {1.0, 2.0, 0.9}, .yaw_rad = 0.2, .size_m = {1.0, 0.6, 1.8}};
    LadderBox after = box;
    EXPECT_FALSE(indexStale(box, after, 0.05, 0.05));
    after.centre_m[0] += 0.04;  // 4 cm: still current
    EXPECT_FALSE(indexStale(box, after, 0.05, 0.05));
    after.centre_m[0] += 0.04;
    EXPECT_TRUE(indexStale(box, after, 0.05, 0.05));
    after = box;
    after.size_m[2] = 2.4;  // the top seen at last
    EXPECT_TRUE(indexStale(box, after, 0.05, 0.05));
    after = box;
    after.yaw_rad += std::numbers::pi;  // the same box
    EXPECT_FALSE(indexStale(box, after, 0.05, 0.05));
    after.yaw_rad += 0.1;
    EXPECT_TRUE(indexStale(box, after, 0.05, 0.05));
}

TEST(IndexStale, AFlagOrAGapChangeWithTheBoxUnchangedIsStale)
{
    const LadderBox box{.centre_m = {1.0, 2.0, 0.9}, .yaw_rad = 0.2, .size_m = {1.0, 0.6, 1.8}};
    LadderBox after = box;
    after.flags = {"lying"};
    EXPECT_TRUE(indexStale(box, after, 0.05, 0.05));
    LadderBox with_two = box;
    with_two.flags = {"possibly_two", "not_confirmed"};
    LadderBox reordered = box;
    reordered.flags = {"not_confirmed", "possibly_two"};
    EXPECT_FALSE(indexStale(with_two, reordered, 0.05, 0.05));
    reordered.flags.emplace_back("one_viewpoint");
    EXPECT_TRUE(indexStale(with_two, reordered, 0.05, 0.05));
    after = box;
    after.gaps = {{.side = "left", .top_in_view = false, .reason = "blocked"}};
    EXPECT_TRUE(indexStale(box, after, 0.05, 0.05));
}

TEST(SideOf, NamesTheQuarterRoundTheLongSideTheCameraStandsIn)
{
    LadderBox ladder = ladderAtOrigin();
    EXPECT_EQ(sideOf(ladder, 2.0, 0.1), Side::kFront);
    EXPECT_EQ(sideOf(ladder, 0.1, 2.0), Side::kLeft);
    EXPECT_EQ(sideOf(ladder, -2.0, -0.1), Side::kBack);
    EXPECT_EQ(sideOf(ladder, 0.0, -2.0), Side::kRight);
    ladder.yaw_rad = std::numbers::pi / 2.0;
    EXPECT_EQ(sideOf(ladder, 0.0, 2.0), Side::kFront);
    EXPECT_EQ(sideOf(ladder, 2.0, 0.0), Side::kRight);
    EXPECT_EQ(nameOf(Side::kBack), "back");
}

constexpr double kNear = 0.05;  // m

TEST(ProjectedBox, SpansTheNearFaceAndNeedsCornersInFront)
{
    const LadderBox ladder = ladderAtOrigin();
    const Intrinsics k{
        .fx = 500.0, .fy = 500.0, .cx = 320.0, .cy = 240.0, .width = 640, .height = 480};
    // The camera 3 m back on -x: the near face is 2.5 m away, so +-0.3 m and +-1 m project to
    // +-60 px and +-200 px round the principal point.
    const cv::Matx44d camera_from_map(0, -1, 0, 0, 0, 0, -1, 1, 1, 0, 0, 3, 0, 0, 0, 1);
    const auto box = projectedBox(ladder, 0.0, 2.0, k, camera_from_map, kNear);
    ASSERT_TRUE(box.has_value());
    const std::array<double, 4> b = box.value_or(std::array<double, 4>{});
    EXPECT_NEAR(b[0], 260.0, 1e-6);  // px
    EXPECT_NEAR(b[1], 40.0, 1e-6);
    EXPECT_NEAR(b[2], 380.0, 1e-6);
    EXPECT_NEAR(b[3], 440.0, 1e-6);
    // The bottom 0.4 m: the lower 80 px of the near face's 400.
    const auto bottom = projectedBox(ladder, 0.0, 0.4, k, camera_from_map, kNear);
    ASSERT_TRUE(bottom.has_value());
    EXPECT_NEAR(bottom.value_or(std::array<double, 4>{})[3], 440.0, 1e-6);
    // Facing away: every corner behind the camera.
    const cv::Matx44d away(0, 1, 0, 0, 0, 0, -1, 1, -1, 0, 0, -3, 0, 0, 0, 1);
    EXPECT_FALSE(projectedBox(ladder, 0.0, 2.0, k, away, kNear).has_value());
    EXPECT_FALSE(projectedBox(ladder, 1.0, 1.0, k, camera_from_map, kNear).has_value());
}

TEST_F(EvidenceStoreTest, IndexListsPlacedFramesWithSidesBandsAndCodes)
{
    EvidenceStore store(root());
    const std::vector<std::uint8_t> jpeg{0xFF, 0xD8, 0xFF, 0xD9};
    const nlohmann::json code{
        {"type", "apriltag"},
        {"id", 8},
        {"payload", ""},
        {"readable", true},
        {"corners_px", {{1, 1}, {2, 1}, {2, 2}, {1, 2}}},
        {"position_map", {0.3, 0.0, 0.9}}};
    const std::string near = store.save(
        "L3",
        jpeg,
        {{"camera", "front_optical"},
         {"station", 2},
         {"posture", "neutral"},
         {"sharpness", 9.0},
         {"intrinsics", intrinsics()},
         {"camera_pose_map", lookingAlongX(-3.0)},
         {"codes", {code}}});
    // 60 m away the ladder covers a fraction of a percent of the image: left out, with the code
    // in view (likely another object's label).
    store.save(
        "L3",
        jpeg,
        {{"camera", "front_optical"},
         {"station", 3},
         {"posture", "neutral"},
         {"intrinsics", intrinsics()},
         {"camera_pose_map", lookingAlongX(-60.0)},
         {"codes", {code}}});
    // No pose (TF failed): left out, its codes still listed.
    store.save(
        "L3",
        jpeg,
        {{"camera", "top_depth"},
         {"station", 2},
         {"posture", "look_down"},
         {"intrinsics", intrinsics()},
         {"camera_pose_map", nullptr},
         {"codes", {code}}});
    LadderBox ladder = ladderAtOrigin();
    ladder.flags = {"fit_not_converged"};
    ladder.gaps = {{.side = "left", .top_in_view = false, .reason = "no way in"}};
    const nlohmann::json index = imageIndex(root() / "L3", "L3", ladder, IndexRule{});
    writeImageIndex(root() / "L3", index);
    std::ifstream in(root() / "L3" / "index.json");
    const nlohmann::json read = nlohmann::json::parse(in);
    EXPECT_EQ(read, index);
    EXPECT_FALSE(std::filesystem::exists(root() / "L3" / "index.json.partial"));
    EXPECT_EQ(index["object"], "L3");
    EXPECT_EQ(index["flags"], nlohmann::json({"fit_not_converged"}));
    EXPECT_EQ(
        index["gaps"],
        nlohmann::json::parse(
            R"([{"side": "left", "top_in_view": false, "reason": "no way in"}])"));
    ASSERT_EQ(index["frames"].size(), 1U);
    const nlohmann::json & frame = index["frames"][0];
    EXPECT_EQ(frame["id"], near);
    EXPECT_EQ(frame["file"], "001.jpg");
    EXPECT_EQ(frame["side"], "back");
    EXPECT_TRUE(frame["overview"].get<bool>());
    for (const char * band : {"bottom", "middle", "top"})
    {
        EXPECT_NEAR(frame["bands"][band].get<double>(), 1.0, 1e-9) << band;
    }
    EXPECT_NEAR(frame["box_px"][0].get<double>(), 260.0, 1e-6);             // px
    EXPECT_NEAR(frame["camera_pose_map"][0][3].get<double>(), -3.0, 1e-9);  // m
    EXPECT_NEAR(frame["camera_pose_map"][0][2].get<double>(), 1.0, 1e-9);   // optical z along x
    ASSERT_EQ(index["codes"].size(), 2U);
    EXPECT_EQ(index["codes"][0]["frame"], near);
    EXPECT_EQ(index["codes"][1]["frame"], "L3-003");
}

TEST(ProjectedBox, ACloseViewKeepsThePartInFrontOfTheLens)
{
    const LadderBox ladder = ladderAtOrigin();
    const Intrinsics k{
        .fx = 500.0, .fy = 500.0, .cx = 320.0, .cy = 240.0, .width = 640, .height = 480};
    // The camera inside the box's depth: the far corners lie ahead,
    // the near ones behind the plane.
    const cv::Matx44d close(0, -1, 0, 0, 0, 0, -1, 1, 1, 0, 0, 0.4, 0, 0, 0, 1);
    const auto box = projectedBox(ladder, 0.0, 2.0, k, close, kNear);
    ASSERT_TRUE(box.has_value());
    EXPECT_LT(box.value_or(std::array<double, 4>{})[0], 0.0);  // spills past the image's edge
    EXPECT_GT(box.value_or(std::array<double, 4>{})[2], 640.0);
}

TEST_F(EvidenceStoreTest, ACloseFrameStaysInTheIndexWithItsCode)
{
    EvidenceStore store(root());
    const std::vector<std::uint8_t> jpeg{0xFF, 0xD8, 0xFF, 0xD9};
    const nlohmann::json code{
        {"type", "apriltag"},
        {"id", 8},
        {"payload", ""},
        {"readable", true},
        {"corners_px", {{1, 1}, {2, 1}, {2, 2}, {1, 2}}},
        {"position_map", {-0.5, 0.0, 0.9}}};
    // Inside the box's depth: the near corners are behind the plane.
    store.save(
        "L3",
        jpeg,
        {{"camera", "front_optical"},
         {"intrinsics", intrinsics()},
         {"camera_pose_map", lookingAlongX(-0.4)},
         {"codes", {code}}});
    const nlohmann::json index = imageIndex(root() / "L3", "L3", ladderAtOrigin(), IndexRule{});
    ASSERT_EQ(index["frames"].size(), 1U);
    EXPECT_EQ(index["codes"].size(), 1U);
}

TEST_F(EvidenceStoreTest, ACodeOutsideTheLadderIsNotListedUnderIt)
{
    EvidenceStore store(root());
    const std::vector<std::uint8_t> jpeg{0xFF, 0xD8, 0xFF, 0xD9};
    nlohmann::json near_code{
        {"type", "apriltag"}, {"id", 8}, {"readable", true}, {"position_map", {0.3, 0.0, 0.9}}};
    nlohmann::json foreign = near_code;
    foreign["id"] = 3;
    foreign["position_map"] = {0.3, 3.0, 0.9};  // 2.7 m beside the box
    nlohmann::json no_depth = near_code;
    no_depth["id"] = 4;
    no_depth["position_map"] = nullptr;
    no_depth["corners_px"] = {{600, 100}, {620, 100}, {620, 120}, {600, 120}};  // outside
    store.save(
        "L3",
        jpeg,
        {{"camera", "front_optical"},
         {"intrinsics", intrinsics()},
         {"camera_pose_map", lookingAlongX(-3.0)},
         {"codes", {near_code, foreign, no_depth}}});
    const nlohmann::json index = imageIndex(root() / "L3", "L3", ladderAtOrigin(), IndexRule{});
    ASSERT_EQ(index["codes"].size(), 1U);
    EXPECT_EQ(index["codes"][0]["id"], 8);
}

TEST_F(EvidenceStoreTest, WriteFileAtomicallyLeavesNoPartialFile)
{
    std::filesystem::create_directories(root());
    const std::string text = "{}";
    EXPECT_FALSE(writeFileAtomically(root() / "a.json", text).has_value());
    EXPECT_EQ(std::filesystem::file_size(root() / "a.json"), text.size());
    EXPECT_FALSE(std::filesystem::exists(root() / "a.json.partial"));
    EXPECT_TRUE(writeFileAtomically(root() / "missing" / "a.json", text).has_value());
}

}  // namespace
}  // namespace sighthound_inspection
