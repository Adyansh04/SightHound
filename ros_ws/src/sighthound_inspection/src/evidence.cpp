/**
 * @file evidence.cpp
 * @brief The evidence store and the depth at a pixel.
 */

#include "sighthound_inspection/evidence.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace sighthound_inspection
{
std::optional<std::string> writeFileAtomically(
    const std::filesystem::path & path, std::span<const char> bytes)
{
    std::filesystem::path partial = path;
    partial += ".partial";
    {
        std::ofstream out(partial, std::ios::binary | std::ios::trunc);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        // Close first: a write error can surface only at the flush.
        out.close();
        if (!out)
        {
            return std::format("could not write {}", partial.string());
        }
    }
    std::error_code error;
    std::filesystem::rename(partial, path, error);
    if (error)
    {
        return std::format("could not replace {}: {}", path.string(), error.message());
    }
    return std::nullopt;
}

namespace
{

void write(const std::filesystem::path & path, std::span<const char> bytes)
{
    if (const auto error = writeFileAtomically(path, bytes))
    {
        throw std::runtime_error(*error);
    }
}

}  // namespace

bool safeId(std::string_view id)
{
    return !id.empty() && std::ranges::all_of(id, [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')
               || c == '_' || c == '-';
    });
}

EvidenceStore::EvidenceStore(std::filesystem::path root) : root_(std::move(root))
{
    std::filesystem::create_directories(root_);
}

std::string EvidenceStore::save(
    const std::string & ladder_id,
    std::span<const std::uint8_t> jpeg,
    nlohmann::json sidecar,
    std::span<const std::uint8_t> depth_png)
{
    if (!safeId(ladder_id))
    {
        throw std::invalid_argument(std::format("unsafe ladder id '{}'", ladder_id));
    }
    const std::filesystem::path folder = root_ / ladder_id;
    auto next = next_.find(ladder_id);
    if (next == next_.end())
    {
        // Number on from what an earlier start of the node left in this run.
        std::filesystem::create_directories(folder);
        int last = 0;
        for (const auto & entry : std::filesystem::directory_iterator(folder))
        {
            const std::string stem = entry.path().stem().string();
            int number = 0;
            const auto [end, error] =
                std::from_chars(stem.data(), stem.data() + stem.size(), number);
            // Only our own frames: a number and nothing else, as a .jpg.
            if (entry.path().extension() == ".jpg" && error == std::errc()
                && end == stem.data() + stem.size())
            {
                last = std::max(last, number);
            }
        }
        next = next_.emplace(ladder_id, last + 1).first;
    }
    const std::string number = std::format("{:03}", next->second++);
    const std::string id = ladder_id + "-" + number;
    sidecar["id"] = id;
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the JPEG's bytes as chars
    const auto * bytes = reinterpret_cast<const char *>(jpeg.data());
    write(folder / (number + ".jpg"), {bytes, jpeg.size()});
    if (!depth_png.empty())
    {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the PNG's bytes as chars
        const auto * depth = reinterpret_cast<const char *>(depth_png.data());
        write(folder / (number + ".depth.png"), {depth, depth_png.size()});
        sidecar["depth"] = number + ".depth.png";
        sidecar["depth_scale"] = 0.001;
    }
    const std::string text = sidecar.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    write(folder / (number + ".json"), text);
    return id;
}

std::optional<std::array<double, 3>> pointAt(
    const cv::Mat & depth_m,
    double fx,
    double fy,
    double cx,
    double cy,
    cv::Point2f pixel,
    int half_px)
{
    if (depth_m.type() != CV_32FC1 || fx <= 0.0 || fy <= 0.0)
    {
        return std::nullopt;
    }
    const int u = cvRound(pixel.x);
    const int v = cvRound(pixel.y);
    std::vector<float> depths;
    for (int r = std::max(0, v - half_px); r <= std::min(depth_m.rows - 1, v + half_px); ++r)
    {
        for (int c = std::max(0, u - half_px); c <= std::min(depth_m.cols - 1, u + half_px); ++c)
        {
            const float z = depth_m.at<float>(r, c);
            if (std::isfinite(z) && z > 0.0F)
            {
                depths.push_back(z);
            }
        }
    }
    if (depths.empty())
    {
        return std::nullopt;
    }
    const auto middle = depths.begin() + static_cast<std::ptrdiff_t>(depths.size() / 2);
    std::nth_element(depths.begin(), middle, depths.end());
    const double z = *middle;
    return std::array<double, 3>{(pixel.x - cx) / fx * z, (pixel.y - cy) / fy * z, z};
}

}  // namespace sighthound_inspection
