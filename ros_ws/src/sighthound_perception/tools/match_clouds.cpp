/**
 * @file match_clouds.cpp
 * @brief Runs the shape match on saved ladder clouds and prints each ranking (an offline check
 *        of model_match against recorded runs).
 *
 *     match_clouds <models dir> <clouds dir>
 *
 * A cloud is `<id>.xyz` (float32 x, y, z per point, map, m) with `<id>.json` beside it: `floor`
 * (m), `lying` (bool), `views` ([[origin x, y, z, axis x, y, z, half field of view rad, range m],
 * ...]) and `truth` (the world's model name, or null). The footprint is the local fit's, from the
 * points below its low band.
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iostream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/model_match.hpp"

namespace
{

using sighthound_perception::FitParams;
using sighthound_perception::LibraryModel;
using sighthound_perception::MatchParams;
using sighthound_perception::Point3;
using sighthound_perception::ViewCone;

/// One cloud's ranking as a line: the truth, the model named (or none), the error, the margin,
/// the time and the best three.
std::string matchOne(
    const std::filesystem::path & path,
    std::span<const LibraryModel> library,
    const MatchParams & params)
{
    const nlohmann::json meta = nlohmann::json::parse(std::ifstream(path));
    std::ifstream raw(std::filesystem::path(path).replace_extension(".xyz"), std::ios::binary);
    const std::vector<char> bytes((std::istreambuf_iterator<char>(raw)), {});
    std::vector<float> values(bytes.size() / sizeof(float));
    std::memcpy(values.data(), bytes.data(), values.size() * sizeof(float));
    const double floor_z = meta.value("floor", 0.0);
    std::vector<Point3> points;
    std::vector<std::array<double, 2>> low;
    for (std::size_t i = 0; i + 2 < values.size(); i += 3)
    {
        points.push_back({.x = values[i], .y = values[i + 1], .z = values[i + 2]});
        if (values[i + 2] - floor_z < 1.2)
        {
            low.push_back({values[i], values[i + 1]});
        }
    }
    std::vector<ViewCone> views;
    for (const auto & v : meta.value("views", nlohmann::json::array()))
    {
        const auto f = [&v](std::size_t k) {
            return v[k].get<float>();
        };
        views.push_back(
            {.origin = {.x = f(0), .y = f(1), .z = f(2)},
             .axis = {.x = f(3), .y = f(4), .z = f(5)},
             .half_fov_rad = v[6].get<double>(),
             .range_m = v[7].get<double>()});
    }
    const std::string id = path.stem().string();
    const auto footprint = sighthound_perception::trimmedFootprint(low, FitParams{});
    if (!footprint)
    {
        return std::format("{}: no footprint", id);
    }
    const auto started = std::chrono::steady_clock::now();
    const auto match = sighthound_perception::matchModel(
        points, views, *footprint, floor_z, meta.value("lying", false), library, params);
    const double took =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    const std::string truth = meta["truth"].is_string() ? meta["truth"].get<std::string>() : "-";
    if (!match)
    {
        return std::format("{:4} truth {:34}: too few points", id, truth);
    }
    std::string line = std::format(
        "{:4} truth {:34} -> {:26} err {:.3f} margin {:.3f} {:.2f}s |",
        id,
        truth,
        match->model.empty() ? "(none)" : match->model,
        match->ranked.front().error_m,
        match->margin_m,
        took);
    for (std::size_t i = 0; i < 3 && i < match->ranked.size(); ++i)
    {
        line += std::format(" {} {:.3f}", match->ranked[i].name, match->ranked[i].score);
    }
    return line;
}

}  // namespace

int main(int argc, char ** argv)
{
    const std::span<char *> args(argv, static_cast<std::size_t>(argc));
    if (args.size() != 3)
    {
        std::cerr << "usage: match_clouds <models dir> <clouds dir>\n";
        return 2;
    }
    try
    {
        const MatchParams params;
        std::vector<std::string> skipped;
        const std::vector<LibraryModel> library =
            sighthound_perception::loadLibrary(args[1], params.voxel_m, params.reach_m, skipped);
        std::cout << std::format("{} models ({} skipped)\n", library.size(), skipped.size());
        std::vector<std::filesystem::path> clouds;
        for (const auto & entry : std::filesystem::directory_iterator(args[2]))
        {
            if (entry.path().extension() == ".json")
            {
                clouds.push_back(entry.path());
            }
        }
        std::ranges::sort(clouds);
        for (const auto & path : clouds)
        {
            std::cout << matchOne(path, library, params) << '\n';
        }
    }
    catch (const std::exception & error)
    {
        std::cerr << "match_clouds: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
