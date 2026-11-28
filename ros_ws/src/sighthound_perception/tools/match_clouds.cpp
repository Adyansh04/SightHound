/**
 * @file match_clouds.cpp
 * @brief Runs the shape match on saved ladder clouds and prints each ranking (an offline check
 *        of model_match against recorded runs).
 *
 *     match_clouds <models dir> <clouds dir>
 *
 * A cloud is `<id>.xyz` (float32 x, y, z per point, map, m) with `<id>.json` beside it: `floor`
 * (m), `lying` (bool), `views` ([[origin x, y, z, axis x, y, z, half field of view rad, range m],
 * ...]) and `truth` (the world's model name, or null). The footprint is the local fit's, from the points below its low band.
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/model_match.hpp"

int main(int argc, char ** argv)
{
    using namespace sighthound_perception;  // NOLINT(google-build-using-namespace) a small tool
    if (argc != 3)
    {
        std::fprintf(stderr, "usage: match_clouds <models dir> <clouds dir>\n");
        return 2;
    }
    const MatchParams params;
    std::vector<std::string> skipped;
    const std::vector<LibraryModel> library = loadLibrary(argv[1], params, skipped);
    std::printf("%zu models (%zu skipped)\n", library.size(), skipped.size());
    std::vector<std::filesystem::path> clouds;
    for (const auto & entry : std::filesystem::directory_iterator(argv[2]))
    {
        if (entry.path().extension() == ".json")
        {
            clouds.push_back(entry.path());
        }
    }
    std::ranges::sort(clouds);
    for (const auto & path : clouds)
    {
        const nlohmann::json meta = nlohmann::json::parse(std::ifstream(path));
        std::ifstream raw(std::filesystem::path(path).replace_extension(".xyz"), std::ios::binary);
        const std::vector<char> bytes((std::istreambuf_iterator<char>(raw)), {});
        std::vector<Point3> points;
        std::vector<std::array<double, 2>> low;
        const double floor_z = meta.value("floor", 0.0);
        std::vector<float> values(bytes.size() / sizeof(float));
        std::memcpy(values.data(), bytes.data(), values.size() * sizeof(float));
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
        const auto footprint = trimmedFootprint(
            low.size() >= 30 ? low : std::vector<std::array<double, 2>>{}, FitParams{});
        if (!footprint)
        {
            std::printf("%s: no footprint\n", path.stem().c_str());
            continue;
        }
        const auto started = std::chrono::steady_clock::now();
        const auto match = matchModel(
            points, views, *footprint, floor_z, meta.value("lying", false), library, params);
        const double took =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        const std::string truth =
            meta["truth"].is_string() ? meta["truth"].get<std::string>() : "-";
        if (!match)
        {
            std::printf("%-4s truth %-34s: too few points\n", path.stem().c_str(), truth.c_str());
            continue;
        }
        std::printf(
            "%-4s truth %-34s -> %-26s err %.3f margin %.3f %.2fs |",
            path.stem().c_str(),
            truth.c_str(),
            match->model.empty() ? "(none)" : match->model.c_str(),
            match->ranked.front().error_m,
            match->margin_m,
            took);
        for (std::size_t i = 0; i < 3 && i < match->ranked.size(); ++i)
        {
            std::printf(" %s %.3f", match->ranked[i].name.c_str(), match->ranked[i].score);
        }
        std::printf("\n");
    }
    return 0;
}
