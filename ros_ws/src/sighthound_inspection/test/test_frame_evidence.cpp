/**
 * @file test_frame_evidence.cpp
 * @brief Depth to metres and to a PNG, ranking by sharpness, a code placed in the map and the
 *        sidecar's fields.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <optional>
#include <vector>

#include "sighthound_inspection/frame_evidence.hpp"

namespace sighthound_inspection
{
namespace
{

TEST(FrameEvidence, DepthInMillimetresBecomesMetres)
{
    const cv::Mat raw(2, 2, CV_16UC1, cv::Scalar(1500));
    const cv::Mat metres = depthMetres(raw, "16UC1");
    ASSERT_EQ(metres.type(), CV_32FC1);
    EXPECT_FLOAT_EQ(metres.at<float>(1, 1), 1.5F);
}

TEST(FrameEvidence, DepthInMetresIsShared)
{
    const cv::Mat raw(2, 2, CV_32FC1, cv::Scalar(2.0));
    EXPECT_EQ(depthMetres(raw, "32FC1").data, raw.data);
}

TEST(FrameEvidence, OtherDepthEncodingGivesNothing)
{
    EXPECT_TRUE(depthMetres(cv::Mat(2, 2, CV_8UC1), "mono8").empty());
}

TEST(FrameEvidence, DepthPngKeepsMillimetresAndZeroesHoles)
{
    cv::Mat metres(1, 4, CV_32FC1);
    metres.at<float>(0, 0) = 1.234F;
    metres.at<float>(0, 1) = std::numeric_limits<float>::quiet_NaN();
    metres.at<float>(0, 2) = std::numeric_limits<float>::infinity();
    metres.at<float>(0, 3) = 66.0F;
    const std::vector<std::uint8_t> png = depthPng(metres);
    const cv::Mat back = cv::imdecode(png, cv::IMREAD_UNCHANGED);
    ASSERT_EQ(back.type(), CV_16UC1);
    EXPECT_EQ(back.at<std::uint16_t>(0, 0), 1234);
    EXPECT_EQ(back.at<std::uint16_t>(0, 1), 0);
    EXPECT_EQ(back.at<std::uint16_t>(0, 2), 0);
    EXPECT_EQ(back.at<std::uint16_t>(0, 3), 0);
}

TEST(FrameEvidence, DepthOfAnotherSizeGivesNoPng)
{
    const cv::Mat depth(4, 4, CV_32FC1, cv::Scalar(1.0));
    EXPECT_TRUE(alignedDepthPng(depth, {8, 8}).empty());
    EXPECT_TRUE(alignedDepthPng(cv::Mat(), {4, 4}).empty());
    EXPECT_FALSE(alignedDepthPng(depth, {4, 4}).empty());
}

TEST(FrameEvidence, SharpestFrameComesFirst)
{
    cv::Mat flat(64, 64, CV_8UC3, cv::Scalar(100, 100, 100));
    cv::Mat chequer = flat.clone();
    for (int r = 0; r < 64; r += 2)
    {
        for (int c = 0; c < 64; c += 2)
        {
            chequer.at<cv::Vec3b>(r, c) = {255, 255, 255};
        }
    }
    const std::vector<RankedFrame> ranked = rankBySharpness({flat, chequer, flat.clone()});
    ASSERT_EQ(ranked.size(), 3U);
    EXPECT_EQ(ranked[0].source, 1U);
    // Equally sharp frames keep the burst's order.
    EXPECT_EQ(ranked[1].source, 0U);
    EXPECT_EQ(ranked[2].source, 2U);
}

TEST(FrameEvidence, CodeIsPlacedInTheMapWithDepth)
{
    CodeHit hit;
    hit.id = 7;
    hit.readable = true;
    hit.corners = {
        cv::Point2f(30, 30), cv::Point2f(34, 30), cv::Point2f(34, 34), cv::Point2f(30, 34)};
    const cv::Mat depth(64, 64, CV_32FC1, cv::Scalar(2.0));
    tf2::Transform pose(tf2::Quaternion(0, 0, 0, 1), tf2::Vector3(1.0, 0.0, 0.0));
    const Pinhole pinhole{.fx = 100.0, .fy = 100.0, .cx = 32.0, .cy = 32.0};
    const std::vector<PlacedCode> placed = placeCodes({hit}, depth, {64, 64}, pinhole, pose, 1);
    ASSERT_EQ(placed.size(), 1U);
    ASSERT_TRUE(placed[0].position_map.has_value());
    EXPECT_NEAR((*placed[0].position_map)[0], 1.0, 1e-6);
    EXPECT_NEAR((*placed[0].position_map)[2], 2.0, 1e-6);
    EXPECT_EQ(placed[0].json.at("id"), 7);
    EXPECT_TRUE(placed[0].json.at("readable").get<bool>());
    EXPECT_EQ(placed[0].json.at("position_map").size(), 3U);
}

TEST(FrameEvidence, CodeWithoutPoseOrAlignedDepthHasNoPosition)
{
    CodeHit hit;
    hit.corners = {
        cv::Point2f(30, 30), cv::Point2f(34, 30), cv::Point2f(34, 34), cv::Point2f(30, 34)};
    const cv::Mat depth(64, 64, CV_32FC1, cv::Scalar(2.0));
    const Pinhole pinhole{.fx = 100.0, .fy = 100.0, .cx = 32.0, .cy = 32.0};
    const tf2::Transform pose = tf2::Transform::getIdentity();
    const auto no_pose = placeCodes({hit}, depth, {64, 64}, pinhole, std::nullopt, 1);
    const auto misaligned = placeCodes({hit}, depth, {128, 128}, pinhole, pose, 1);
    EXPECT_FALSE(no_pose.at(0).position_map.has_value());
    EXPECT_TRUE(no_pose.at(0).json.at("position_map").is_null());
    EXPECT_FALSE(misaligned.at(0).position_map.has_value());
}

TEST(FrameEvidence, SidecarCarriesTheFrameFacts)
{
    SidecarFields fields;
    fields.ladder_id = "L2";
    fields.camera = "front_optical";
    fields.frame_id = "optical";
    fields.stamp_sec = 12;
    fields.stamp_nanosec = 34;
    fields.burst_frames = 5;
    fields.size_px = {640, 480};
    fields.pinhole = {.fx = 600.0, .fy = 601.0, .cx = 320.0, .cy = 240.0};
    const nlohmann::json sidecar = sidecarJson(fields, nlohmann::json::array());
    EXPECT_EQ(sidecar.at("ladder_id"), "L2");
    EXPECT_EQ(sidecar.at("stamp").at("nanosec"), 34);
    EXPECT_EQ(sidecar.at("size_px"), (nlohmann::json{640, 480}));
    EXPECT_EQ(sidecar.at("intrinsics").at("fy"), 601.0);
    EXPECT_EQ(sidecar.at("intrinsics").at("width"), 640);
    EXPECT_TRUE(sidecar.at("camera_pose_map").is_null());
    EXPECT_TRUE(sidecar.at("codes").is_array());
}

}  // namespace
}  // namespace sighthound_inspection
