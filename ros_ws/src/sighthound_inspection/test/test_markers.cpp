/**
 * @file test_markers.cpp
 * @brief Label codes in synthetic frames: each family found with its id or text, a tag seen
 *        side-on or too small not readable, blur lowering sharpness, the best hit, bad input.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "sighthound_inspection/markers.hpp"

namespace sighthound_inspection
{
namespace
{

/// A white 640 x 480 frame with a tag @p side_px wide at (200, 120), squeezed along x to
/// @p squeeze of its width.
cv::Mat tagFrame(
    cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary, int id, int side_px, double squeeze)
{
    cv::Mat tag;
    cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(dictionary), id, side_px, tag, 1);
    cv::Mat frame(480, 640, CV_8UC1, cv::Scalar(255));
    cv::Mat squeezed;
    cv::resize(
        tag,
        squeezed,
        {std::max(1, static_cast<int>(side_px * squeeze)), side_px},
        0,
        0,
        cv::INTER_AREA);
    squeezed.copyTo(frame(cv::Rect(200, 120, squeezed.cols, squeezed.rows)));
    return frame;
}

/// A white frame with a QR code of @p text, @p px_per_module wide modules, at (150, 100).
cv::Mat qrFrame(const std::string & text, int px_per_module, int & modules)
{
    cv::Mat code;
    cv::QRCodeEncoder::create()->encode(text, code);
    modules = code.cols;
    cv::Mat big;
    cv::resize(code, big, {}, px_per_module, px_per_module, cv::INTER_NEAREST);
    cv::Mat frame(480, 640, CV_8UC1, cv::Scalar(255));
    big.copyTo(frame(cv::Rect(150, 100, big.cols, big.rows)));
    return frame;
}

TEST(MarkerDetector, FindsAnAprilTagWithItsIdAndQuality)
{
    const MarkerDetector detector(MarkerSearch{});
    const auto hits = detector.detect(tagFrame(cv::aruco::DICT_APRILTAG_36h11, 7, 200, 1.0));
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].type, CodeType::kAprilTag);
    EXPECT_EQ(hits[0].id, 7);
    EXPECT_NEAR(hits[0].px_per_cell, 25.0, 1.0);  // 200 px over 8 cells
    EXPECT_LT(hits[0].skew_deg, 5.0);
    EXPECT_GT(hits[0].sharpness, 0.0);
    EXPECT_TRUE(hits[0].readable);
    EXPECT_EQ(nameOf(hits[0].type), "apriltag");
}

TEST(MarkerDetector, FindsAnArucoTagInAColourFrame)
{
    const MarkerDetector detector(MarkerSearch{});
    cv::Mat colour;
    cv::cvtColor(tagFrame(cv::aruco::DICT_6X6_250, 42, 160, 1.0), colour, cv::COLOR_GRAY2BGR);
    const auto hits = detector.detect(colour);
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].type, CodeType::kAruco);
    EXPECT_EQ(hits[0].id, 42);
}

TEST(MarkerDetector, ReadsAQrCodesText)
{
    int modules = 0;
    const cv::Mat frame = qrFrame("L3;06/2027", 8, modules);
    MarkerSearch search;
    search.apriltag = false;
    search.aruco = false;
    search.qr_modules = modules - 4;  // the encoder's image has a 2-module quiet zone each side
    const auto hits = MarkerDetector(search).detect(frame);
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_EQ(hits[0].type, CodeType::kQr);
    EXPECT_EQ(hits[0].payload, "L3;06/2027");
    EXPECT_NEAR(hits[0].px_per_cell, 8.0, 0.5);
    EXPECT_TRUE(hits[0].readable);
}

TEST(MarkerDetector, ATagSeenSideOnIsNotReadable)
{
    // Squeezed to half its width: seen 60 deg off its normal.
    const auto hits =
        MarkerDetector(MarkerSearch{}).detect(tagFrame(cv::aruco::DICT_6X6_250, 3, 200, 0.5));
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_NEAR(hits[0].skew_deg, 60.0, 3.0);
    EXPECT_FALSE(hits[0].readable);
}

TEST(MarkerDetector, TooFewPixelsPerCellIsNotReadable)
{
    MarkerSearch search;
    search.min_px_per_cell_apriltag = 30.0;
    const auto hits =
        MarkerDetector(search).detect(tagFrame(cv::aruco::DICT_APRILTAG_36h11, 1, 200, 1.0));
    ASSERT_EQ(hits.size(), 1U);
    EXPECT_FALSE(hits[0].readable);
}

TEST(MarkerDetector, NothingInABlankOrUnsupportedFrame)
{
    const MarkerDetector detector(MarkerSearch{});
    EXPECT_TRUE(detector.detect(cv::Mat(480, 640, CV_8UC1, cv::Scalar(255))).empty());
    EXPECT_TRUE(detector.detect(cv::Mat()).empty());
    EXPECT_TRUE(detector.detect(cv::Mat(10, 10, CV_32FC1, cv::Scalar(0.0F))).empty());
}

TEST(MarkerDetector, RefusesLimitsOutOfRange)
{
    MarkerSearch search;
    search.max_skew_deg = 90.0;
    EXPECT_THROW(MarkerDetector{search}, std::invalid_argument);
    search = MarkerSearch{};
    search.min_px_per_cell_aruco = 0.0;
    EXPECT_THROW(MarkerDetector{search}, std::invalid_argument);
}

TEST(Sharpness, BlurLowersIt)
{
    const cv::Mat sharp = tagFrame(cv::aruco::DICT_APRILTAG_36h11, 5, 200, 1.0);
    cv::Mat blurred;
    cv::GaussianBlur(sharp, blurred, {9, 9}, 3.0);
    const std::vector<cv::Point2f> quad{{200, 120}, {400, 120}, {400, 320}, {200, 320}};
    EXPECT_GT(sharpness(sharp, quad), 4.0 * sharpness(blurred, quad));
    EXPECT_GT(sharpness(sharp, {}), 0.0);
    EXPECT_EQ(sharpness(cv::Mat(), quad), 0.0);
}

TEST(BestHit, TheLargestReadableOne)
{
    std::vector<CodeHit> hits(3);
    hits[0].shortest_side_px = 90.0;
    hits[0].readable = true;
    hits[1].shortest_side_px = 200.0;  // the largest, but skewed
    hits[2].shortest_side_px = 120.0;
    hits[2].readable = true;
    EXPECT_EQ(bestHit(hits), std::optional<std::size_t>(2));
    hits[0].readable = false;
    hits[2].readable = false;
    EXPECT_FALSE(bestHit(hits).has_value());
}

}  // namespace
}  // namespace sighthound_inspection
