/**
 * @file markers.cpp
 * @brief Label codes in a frame with OpenCV's aruco (contrib) and QR detectors.
 */

#include "sighthound_inspection/markers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace sighthound_inspection
{
namespace
{

/// Cells across an AprilTag 36h11 or ArUco 6x6 quad: 6 data cells inside a one-cell border.
constexpr double kTagCells = 8.0;

/// Fills a hit's quality from its corners.
void measure(
    CodeHit & hit, const cv::Mat & grey, double cells, double min_px_per_cell, double max_skew_deg)
{
    std::array<double, 4> sides{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        sides.at(i) = cv::norm(hit.corners.at(i) - hit.corners.at((i + 1) % 4));
    }
    hit.shortest_side_px = *std::ranges::min_element(sides);
    // A square turned away shortens along one axis: opposite sides keep their mean length.
    const double first = (sides[0] + sides[2]) / 2.0;
    const double second = (sides[1] + sides[3]) / 2.0;
    const double longer = std::max(first, second);
    hit.skew_deg = longer > 0.0
                       ? std::acos(std::min(first, second) / longer) * 180.0 / std::numbers::pi
                       : 90.0;
    hit.px_per_cell = hit.shortest_side_px / cells;
    hit.sharpness = sharpness(grey, hit.corners);
    hit.readable = hit.px_per_cell >= min_px_per_cell && hit.skew_deg <= max_skew_deg;
}

}  // namespace

std::string_view nameOf(CodeType type)
{
    switch (type)
    {
        case CodeType::kAruco:
            return "aruco";
        case CodeType::kQr:
            return "qr";
        case CodeType::kAprilTag:
            break;
    }
    return "apriltag";
}

MarkerDetector::MarkerDetector(const MarkerSearch & search) : search_(search)
{
    if (search.min_px_per_cell_apriltag <= 0.0 || search.min_px_per_cell_aruco <= 0.0
        || search.min_px_per_module_qr <= 0.0 || search.qr_modules < 21
        || search.max_skew_deg <= 0.0 || search.max_skew_deg >= 90.0)
    {
        throw std::invalid_argument(
            "marker search: px per cell must be positive, qr_modules at least 21 and the skew "
            "limit between 0 and 90 deg");
    }
}

std::vector<CodeHit> MarkerDetector::detect(const cv::Mat & image) const
{
    cv::Mat grey;
    if (image.empty())
    {
        return {};
    }
    if (image.type() == CV_8UC3)
    {
        cv::cvtColor(image, grey, cv::COLOR_BGR2GRAY);
    }
    else if (image.type() == CV_8UC1)
    {
        grey = image;
    }
    else
    {
        return {};
    }
    std::vector<CodeHit> hits;
    const auto tags =
        [&](cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary, CodeType type, double min_px) {
            std::vector<std::vector<cv::Point2f>> corners;
            std::vector<int> ids;
            cv::aruco::detectMarkers(
                grey,
                cv::aruco::getPredefinedDictionary(dictionary),
                corners,
                ids,
                cv::aruco::DetectorParameters::create());
            for (std::size_t i = 0; i < ids.size(); ++i)
            {
                CodeHit hit;
                hit.type = type;
                hit.id = ids[i];
                std::ranges::copy(corners[i], hit.corners.begin());
                measure(hit, grey, kTagCells, min_px, search_.max_skew_deg);
                hits.push_back(std::move(hit));
            }
        };
    if (search_.apriltag)
    {
        tags(cv::aruco::DICT_APRILTAG_36h11, CodeType::kAprilTag, search_.min_px_per_cell_apriltag);
    }
    if (search_.aruco)
    {
        tags(cv::aruco::DICT_6X6_250, CodeType::kAruco, search_.min_px_per_cell_aruco);
    }
    if (search_.qr)
    {
        cv::QRCodeDetector qr;
        std::vector<cv::Point2f> points;
        if (qr.detectMulti(grey, points))
        {
            for (std::size_t q = 0; q + 4 <= points.size(); q += 4)
            {
                CodeHit hit;
                hit.type = CodeType::kQr;
                std::copy_n(
                    points.begin() + static_cast<std::ptrdiff_t>(q), 4, hit.corners.begin());
                const std::vector<cv::Point2f> quad(hit.corners.begin(), hit.corners.end());
                hit.payload = qr.decode(grey, quad);
                measure(
                    hit,
                    grey,
                    static_cast<double>(search_.qr_modules),
                    search_.min_px_per_module_qr,
                    search_.max_skew_deg);
                // A QR that did not decode names nothing, however large and square it is.
                hit.readable = hit.readable && !hit.payload.empty();
                hits.push_back(std::move(hit));
            }
        }
    }
    return hits;
}

double sharpness(const cv::Mat & grey, std::span<const cv::Point2f> polygon)
{
    if (grey.empty() || grey.type() != CV_8UC1)
    {
        return 0.0;
    }
    const cv::Rect frame(0, 0, grey.cols, grey.rows);
    std::vector<cv::Point> outline;
    for (const cv::Point2f & p : polygon)
    {
        outline.emplace_back(cvRound(p.x), cvRound(p.y));
    }
    const cv::Rect box = outline.empty() ? frame : (cv::boundingRect(outline) & frame);
    if (box.area() < 9)
    {
        return 0.0;
    }
    cv::Mat laplacian;
    cv::Laplacian(grey(box), laplacian, CV_64F);
    cv::Mat inside(box.size(), CV_8UC1, cv::Scalar(255));
    if (!outline.empty())
    {
        inside.setTo(0);
        for (cv::Point & p : outline)
        {
            p -= box.tl();
        }
        cv::fillConvexPoly(inside, outline, cv::Scalar(255));
    }
    cv::Scalar mean;
    cv::Scalar deviation;
    cv::meanStdDev(laplacian, mean, deviation, inside);
    return deviation[0] * deviation[0];
}

std::optional<std::size_t> bestHit(std::span<const CodeHit> hits)
{
    std::optional<std::size_t> best;
    for (std::size_t i = 0; i < hits.size(); ++i)
    {
        if (hits[i].readable && (!best || hits[i].shortest_side_px > hits[*best].shortest_side_px))
        {
            best = i;
        }
    }
    return best;
}

}  // namespace sighthound_inspection
