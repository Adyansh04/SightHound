/**
 * @file model_library.cpp
 * @brief Reads the asset library's models: manifests, surface samples and label faces.
 */

#include "sighthound_perception/model_library.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iterator>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/voxel_grid.hpp"

namespace sighthound_perception
{
namespace
{

/// A manifest's first label box as a face, the normal away from the model's middle; none without
/// one, and a note in @p skipped when it is malformed.
[[nodiscard]] std::optional<LabelFace> labelOf(
    const nlohmann::json & manifest,
    std::span<const Point3> points,
    const std::string & name,
    std::vector<std::string> & skipped)
{
    const auto boxes = manifest.value("part_boxes", nlohmann::json::object());
    if (!boxes.contains("label") || !boxes["label"].is_array() || boxes["label"].empty())
    {
        return std::nullopt;
    }
    try
    {
        const auto & box = boxes["label"][0];
        const auto [lo, hi] = boundsOf(points);
        return labelFace(
            box.at("min_m").get<std::array<double, 3>>(),
            box.at("size_m").get<std::array<double, 3>>(),
            {(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0});
    }
    catch (const nlohmann::json::exception & bad)
    {
        skipped.push_back(std::format("{}: label box unreadable ({})", name, bad.what()));
        return std::nullopt;
    }
}

}  // namespace

bool readSurfacePly(
    const std::filesystem::path & path, std::vector<Point3> & points, std::vector<Point3> & normals)
{
    static_assert(std::endian::native == std::endian::little, "the PLY is read as little-endian");
    std::error_code error;
    const std::uintmax_t file_bytes = std::filesystem::file_size(path, error);
    std::ifstream in(path, std::ios::binary);
    if (error || !in)
    {
        return false;
    }
    std::string line;
    std::size_t count = 0;
    std::vector<std::string> properties;
    bool binary = false;
    while (std::getline(in, line) && line != "end_header")
    {
        if (line.starts_with("format binary_little_endian"))
        {
            binary = true;
        }
        else if (line.starts_with("element vertex "))
        {
            const std::string digits = line.substr(15);
            const auto [end, parsed] =
                std::from_chars(digits.data(), digits.data() + digits.size(), count);
            if (digits.empty() || parsed != std::errc() || end != digits.data() + digits.size())
            {
                return false;
            }
        }
        else if (line.starts_with("property float "))
        {
            properties.push_back(line.substr(15));
        }
    }
    const std::vector<std::string> expected{"x", "y", "z", "nx", "ny", "nz"};
    if (line != "end_header" || !binary || properties != expected || count == 0
        || count > kMaxSurfacePoints)
    {
        return false;
    }
    // The file must hold what the header says before anything of that size is allocated.
    const std::size_t body_bytes = count * 6 * sizeof(float);
    const auto header_bytes = static_cast<std::uintmax_t>(in.tellg());
    if (file_bytes < header_bytes + body_bytes)
    {
        return false;
    }
    std::vector<float> data(count * 6);
    in.read(reinterpret_cast<char *>(data.data()), static_cast<std::streamsize>(body_bytes));
    if (!in || !std::ranges::all_of(data, [](float v) { return std::isfinite(v); }))
    {
        return false;
    }
    points.resize(count);
    normals.resize(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        points[i] = {.x = data[i * 6], .y = data[(i * 6) + 1], .z = data[(i * 6) + 2]};
        normals[i] = {.x = data[(i * 6) + 3], .y = data[(i * 6) + 4], .z = data[(i * 6) + 5]};
    }
    return true;
}

std::vector<LibraryModel> loadLibrary(
    const std::filesystem::path & dir,
    double voxel_m,
    double reach_m,
    std::vector<std::string> & skipped)
{
    std::vector<LibraryModel> library;
    std::error_code error;
    if (!std::filesystem::is_directory(dir, error))
    {
        skipped.push_back(std::format("{}: no such folder", dir.string()));
        return library;
    }
    std::vector<std::filesystem::path> manifests;
    for (const auto & entry : std::filesystem::directory_iterator(dir, error))
    {
        if (entry.path().extension() == ".json")
        {
            manifests.push_back(entry.path());
        }
    }
    std::ranges::sort(manifests);
    std::set<std::string> names;
    for (const std::filesystem::path & path : manifests)
    {
        const std::string file = path.filename().string();
        try
        {
            nlohmann::json manifest;
            {
                std::ifstream in(path);
                manifest = nlohmann::json::parse(in);
            }
            const std::string name = manifest.value("name", path.stem().string());
            if (manifest.contains("defects") && !manifest["defects"].empty())
            {
                continue;  // A defect variant shares its sound model's shape and facts.
            }
            if (!manifest.contains("surface") || !manifest["surface"].is_string())
            {
                skipped.push_back(std::format("{}: no surface sample", name));
                continue;
            }
            // decide() finds a model by its name: two with one name would answer for each other.
            if (!names.insert(name).second)
            {
                skipped.push_back(std::format("{}: {} repeats the name {}", file, file, name));
                continue;
            }
            LibraryModel model{
                .name = name,
                .type = manifest.value("type", std::string{}),
                .facts = manifest.value("facts", nlohmann::json::object()).dump(),
                .points = {},
                .normals = {},
                .grid = {},
                .label = std::nullopt};
            if (!readSurfacePly(
                    dir / manifest["surface"].get<std::string>(), model.points, model.normals))
            {
                skipped.push_back(std::format("{}: surface sample unreadable", name));
                names.erase(name);
                continue;
            }
            model.grid = NearestGrid(model.points, voxel_m, reach_m);
            model.label = labelOf(manifest, model.points, name, skipped);
            library.push_back(std::move(model));
        }
        catch (const nlohmann::json::exception & bad)
        {
            skipped.push_back(std::format("{}: unreadable ({})", file, bad.what()));
        }
    }
    return library;
}

LabelFace labelFace(
    const std::array<double, 3> & min_m,
    const std::array<double, 3> & size_m,
    const std::array<double, 3> & middle)
{
    const Vec3 centre{
        min_m[0] + (size_m[0] / 2.0), min_m[1] + (size_m[1] / 2.0), min_m[2] + (size_m[2] / 2.0)};
    const auto thin =
        static_cast<std::size_t>(std::distance(size_m.begin(), std::ranges::min_element(size_m)));
    Vec3 normal{};
    normal[thin] = centre[thin] >= middle[thin] ? 1.0 : -1.0;
    return {.centre = point(centre), .normal = point(normal)};
}

}  // namespace sighthound_perception
