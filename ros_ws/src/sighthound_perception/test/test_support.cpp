/**
 * @file test_support.cpp
 * @brief The shared checks: counts, the period gate, pending requests, voxel keys and checked
 *        image views.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "sighthound_perception/image_view.hpp"
#include "sighthound_perception/params.hpp"
#include "sighthound_perception/pending_requests.hpp"
#include "sighthound_perception/period_gate.hpp"
#include "sighthound_perception/voxel_key.hpp"

namespace sighthound_perception
{
namespace
{

TEST(Params, ANegativeCountStopsTheNodeInsteadOfWrapping)
{
    EXPECT_EQ(countOf("window_images", 5), 5U);
    EXPECT_EQ(countOf("window_images", 0), 0U);
    EXPECT_THROW(static_cast<void>(countOf("window_images", -1)), std::invalid_argument);
    EXPECT_EQ(intWithin("stride_px", 4, 1, 100), 4);
    EXPECT_THROW(static_cast<void>(intWithin("stride_px", 0, 1, 100)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(intWithin("stride_px", 101, 1, 100)), std::invalid_argument);
}

TEST(PeriodGate, LetsOneStampThroughPerPeriodAndRestartsAfterABackwardJump)
{
    PeriodGate gate(0.3);
    EXPECT_TRUE(gate.pass(10.0));
    EXPECT_FALSE(gate.pass(10.1));
    EXPECT_TRUE(gate.pass(10.31));
    // A simulator reset: time goes back to 2 s, and frames must not wait until 10.6 s.
    EXPECT_TRUE(gate.pass(2.0));
    EXPECT_FALSE(gate.pass(2.1));
    EXPECT_TRUE(gate.pass(2.4));
}

TEST(PendingRequests, AnUnansweredRequestExpiresAndAnAnsweredOneDoesNot)
{
    PendingRequests pending;
    pending.add(7, 100.0);
    pending.add(8, 105.0);
    EXPECT_TRUE(pending.remove(8));  // answered
    EXPECT_FALSE(pending.remove(8));
    EXPECT_TRUE(pending.takeExpired(109.0, 10.0).empty());
    const auto late = pending.takeExpired(111.0, 10.0);
    ASSERT_EQ(late.size(), 1U);
    EXPECT_EQ(late[0], 7);
    EXPECT_EQ(pending.size(), 0U);
    // Taken once: a second look finds nothing.
    EXPECT_TRUE(pending.takeExpired(200.0, 10.0).empty());
}

TEST(VoxelKey, RoundTripsAndRefusesWhatWouldAliasAFarawayVoxel)
{
    const auto key = voxelKey({1.23, -4.56, 0.07}, 0.05);
    ASSERT_TRUE(key.has_value());
    const auto centre = voxelCentre(*key, 0.05);
    EXPECT_NEAR(centre[0], 1.225, 1e-9);
    EXPECT_NEAR(centre[1], -4.575, 1e-9);
    EXPECT_NEAR(centre[2], 0.075, 1e-9);
    // 2^20 voxels of 5 cm is 52 km: past it the old packing wrapped onto a near voxel.
    EXPECT_FALSE(voxelKey({60000.0, 0.0, 0.0}, 0.05).has_value());
    EXPECT_FALSE(voxelKey({0.0, -60000.0, 0.0}, 0.05).has_value());
    EXPECT_FALSE(voxelKey({std::nan(""), 0.0, 0.0}, 0.05).has_value());
    EXPECT_FALSE(voxelKey({0.0, 0.0, std::numeric_limits<double>::infinity()}, 0.05).has_value());
}

ImageRef refOf(
    const std::vector<std::uint8_t> & bytes,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t step,
    std::string_view encoding)
{
    return {
        .encoding = encoding,
        .width = width,
        .height = height,
        .step = step,
        .big_endian = false,
        .data = bytes};
}

TEST(ImageView, ADepthImageNeedsAllItsRowsAndATightStep)
{
    const std::vector<std::uint8_t> full(4 * 3 * 2, 0);
    const auto view = depthMillimetres(refOf(full, 4, 3, 8, "16UC1"));
    ASSERT_TRUE(view.has_value());
    EXPECT_EQ(view->size(), 12U);
    const std::vector<std::uint8_t> shortBuffer(4 * 3 * 2 - 1, 0);
    EXPECT_FALSE(depthMillimetres(refOf(shortBuffer, 4, 3, 8, "16UC1")).has_value());
    EXPECT_FALSE(depthMillimetres(refOf(full, 4, 3, 8, "32FC1")).has_value());
    EXPECT_FALSE(depthMillimetres(refOf({}, 4, 3, 8, "16UC1")).has_value());
    EXPECT_FALSE(depthMillimetres(refOf(full, 0, 3, 0, "16UC1")).has_value());
    ImageRef big = refOf(full, 4, 3, 8, "16UC1");
    big.big_endian = true;
    EXPECT_FALSE(depthMillimetres(big).has_value());
}

TEST(ImageView, AMaskReplyShorterThanItsHeaderSaysIsNotAMask)
{
    // 10 x 10 mono8 with a step of 12 needs 120 bytes: the last row would be read past the end.
    const std::vector<std::uint8_t> shortReply(100, 1);
    EXPECT_FALSE(isMask(refOf(shortReply, 10, 10, 12, "mono8")));
    const std::vector<std::uint8_t> whole(120, 1);
    EXPECT_TRUE(isMask(refOf(whole, 10, 10, 12, "mono8")));
    EXPECT_FALSE(isMask(refOf(whole, 10, 10, 9, "mono8")));
    EXPECT_FALSE(isMask(refOf(whole, 10, 10, 12, "rgb8")));
    // A header whose step times height overflows 64 bits must not pass for a long buffer.
    EXPECT_FALSE(isMask(refOf(whole, 10, 0xFFFFFFFFU, 0xFFFFFFFFU, "mono8")));
}

TEST(ImageView, IntrinsicsOfAnotherResolutionAreRefused)
{
    const Pinhole info{
        .fx = 600.0, .fy = 600.0, .cx = 320.0, .cy = 240.0, .width = 640, .height = 480};
    EXPECT_TRUE(pinholeFor(info, 640, 480).has_value());
    EXPECT_FALSE(pinholeFor(info, 1280, 720).has_value());
    EXPECT_FALSE(pinholeFor(info, 0, 0).has_value());
    Pinhole flat = info;
    flat.fx = 0.0;
    EXPECT_FALSE(pinholeFor(flat, 640, 480).has_value());
    flat.fx = std::nan("");
    EXPECT_FALSE(pinholeFor(flat, 640, 480).has_value());
}

TEST(ImageView, ColourAndDepthFarApartAreNotPaired)
{
    EXPECT_TRUE(framesPaired(10.0, 10.15, 0.19));
    EXPECT_TRUE(framesPaired(10.15, 10.0, 0.19));
    EXPECT_FALSE(framesPaired(10.0, 10.3, 0.19));
}

}  // namespace
}  // namespace sighthound_perception
