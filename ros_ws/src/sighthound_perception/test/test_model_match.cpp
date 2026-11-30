#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <ios>
#include <numbers>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/model_match.hpp"

namespace sighthound_perception
{
namespace
{

using Vec = std::array<double, 3>;

// The value of an optional the test asserted is set (the check below keeps the analysis sure).
template <typename T>
const T & checked(const std::optional<T> & value)
{
    if (!value)
    {
        throw std::logic_error("an optional the test asserted is empty");
    }
    return *value;
}

struct Surface
{
    std::vector<Point3> points;
    std::vector<Point3> normals;

    // Samples a segment every step_m, once on each side (normal and its opposite).
    void segment(const Vec & a, const Vec & b, const Vec & normal, double step_m)
    {
        const double length = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        const int n = static_cast<int>(length / step_m) + 1;
        for (int i = 0; i <= n; ++i)
        {
            const double t = static_cast<double>(i) / n;
            const Point3 p{
                .x = static_cast<float>(a[0] + (t * (b[0] - a[0]))),
                .y = static_cast<float>(a[1] + (t * (b[1] - a[1]))),
                .z = static_cast<float>(a[2] + (t * (b[2] - a[2])))};
            for (const double side : {1.0, -1.0})
            {
                points.push_back(p);
                normals.push_back(
                    {.x = static_cast<float>(side * normal[0]),
                     .y = static_cast<float>(side * normal[1]),
                     .z = static_cast<float>(side * normal[2])});
            }
        }
    }

    // A horizontal plate (a step) from (x0, y0) to (x1, y1) at height z, sampled every step_m.
    void plate(double x0, double x1, double y0, double y1, double z, double step_m)
    {
        const int columns = static_cast<int>(std::floor(((x1 - x0) / step_m) + 1e-9));
        for (int i = 0; i <= columns; ++i)
        {
            const double x = x0 + (i * step_m);
            segment({x, y0, z}, {x, y1, z}, {0.0, 0.0, 1.0}, step_m);
        }
    }
};

// An A-frame step ladder: front legs from x = -spread/2, rear legs from +spread/2, meeting at the
// top; `steps` treads between the front legs, evenly up to the top.
LibraryModel stepLadder(
    const std::string & name,
    const std::string & facts,
    int steps,
    double height_m,
    double width_m = 0.5,
    double spread_m = 0.9)
{
    Surface s;
    const double half = width_m / 2.0;
    for (const double y : {-half, half})
    {
        s.segment({-spread_m / 2.0, y, 0.0}, {0.0, y, height_m}, {-1.0, 0.0, 0.0}, 0.01);
        s.segment({spread_m / 2.0, y, 0.0}, {0.0, y, height_m}, {1.0, 0.0, 0.0}, 0.01);
    }
    for (int i = 1; i <= steps; ++i)
    {
        const double z = height_m * i / (steps + 1);
        const double x = -spread_m / 2.0 * (1.0 - (z / height_m));
        s.plate(x, x + 0.1, -half, half, z, 0.02);
    }
    const MatchParams params;
    return {
        .name = name,
        .type = "stehleiter",
        .facts = facts,
        .points = s.points,
        .normals = s.normals,
        .grid = NearestGrid(s.points, params.voxel_m, params.reach_m)};
}

// A straight ladder standing upright in its own frame: two rails across y, rungs between.
LibraryModel leaningLadder(const std::string & name, int rungs, double length_m)
{
    Surface s;
    for (const double y : {-0.25, 0.25})
    {
        s.segment({0.0, y, 0.0}, {0.0, y, length_m}, {1.0, 0.0, 0.0}, 0.01);
        s.segment({0.05, y, 0.0}, {0.05, y, length_m}, {1.0, 0.0, 0.0}, 0.01);
    }
    for (int i = 1; i <= rungs; ++i)
    {
        const double z = length_m * i / (rungs + 1);
        s.segment({0.025, -0.25, z}, {0.025, 0.25, z}, {0.0, 0.0, 1.0}, 0.01);
    }
    const MatchParams params;
    return {
        .name = name,
        .type = "anlegeleiter",
        .facts = R"({"steps":)" + std::to_string(rungs) + "}",
        .points = s.points,
        .normals = s.normals,
        .grid = NearestGrid(s.points, params.voxel_m, params.reach_m)};
}

using Mat = std::array<double, 9>;

Mat rotationZ(double a)
{
    return {std::cos(a), -std::sin(a), 0.0, std::sin(a), std::cos(a), 0.0, 0.0, 0.0, 1.0};
}

Mat rotationY(double a)
{
    return {std::cos(a), 0.0, std::sin(a), 0.0, 1.0, 0.0, -std::sin(a), 0.0, std::cos(a)};
}

Mat times(const Mat & a, const Mat & b)
{
    Mat out{};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            for (int k = 0; k < 3; ++k)
            {
                out[(r * 3) + c] += a[(r * 3) + k] * b[(k * 3) + c];
            }
        }
    }
    return out;
}

Vec turn(const Mat & r, const Point3 & p)
{
    return {
        (r[0] * p.x) + (r[1] * p.y) + (r[2] * p.z),
        (r[3] * p.x) + (r[4] * p.y) + (r[5] * p.z),
        (r[6] * p.x) + (r[7] * p.y) + (r[8] * p.z)};
}

struct Scene
{
    std::vector<Point3> points;
    std::vector<ViewCone> views;
    Footprint footprint;
};

// A camera at `origin` looking at the ladder's middle, a RealSense-like cone.
ViewCone coneAt(const Vec & origin, double x, double y)
{
    const Vec d{x - origin[0], y - origin[1], 1.0 - origin[2]};
    const double n = std::hypot(d[0], d[1], d[2]);
    return {
        .origin =
            {.x = static_cast<float>(origin[0]),
             .y = static_cast<float>(origin[1]),
             .z = static_cast<float>(origin[2])},
        .axis =
            {.x = static_cast<float>(d[0] / n),
             .y = static_cast<float>(d[1] / n),
             .z = static_cast<float>(d[2] / n)},
        .half_fov_rad = 0.7,
        .range_m = 8.0};
}

// The model placed by `rotation` with its base on the floor (z = 0) round (x, y), seen from
// `origin` and, unless `one_place`, from a second place 0.6 rad round the ladder: only the
// surface facing a camera, with 4 mm of noise.
Scene see(
    const LibraryModel & model,
    const Mat & rotation,
    double x,
    double y,
    const Vec & origin,
    bool one_place = false)
{
    std::vector<Vec> origins{origin};
    if (!one_place)
    {
        const double c = std::cos(0.6);
        const double s = std::sin(0.6);
        const double ox = origin[0] - x;
        const double oy = origin[1] - y;
        origins.push_back({x + (c * ox) - (s * oy), y + (s * ox) + (c * oy), origin[2]});
    }
    std::vector<Vec> placed;
    double min_z = 1e9;
    for (const Point3 & p : model.points)
    {
        placed.push_back(turn(rotation, p));
        min_z = std::min(min_z, placed.back()[2]);
    }
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 0.004);
    Scene scene;
    for (const Vec & o : origins)
    {
        scene.views.push_back(coneAt(o, x, y));
    }
    std::vector<std::array<double, 2>> low;
    for (std::size_t i = 0; i < placed.size(); ++i)
    {
        const Vec w{placed[i][0] + x, placed[i][1] + y, placed[i][2] - min_z};
        const Vec n = turn(rotation, model.normals[i]);
        const bool facing = std::ranges::any_of(origins, [&](const Vec & o) {
            return (n[0] * (o[0] - w[0])) + (n[1] * (o[1] - w[1])) + (n[2] * (o[2] - w[2])) > 0.0;
        });
        if (!facing)
        {
            continue;
        }
        const Point3 p{
            .x = static_cast<float>(w[0] + noise(rng)),
            .y = static_cast<float>(w[1] + noise(rng)),
            .z = static_cast<float>(w[2] + noise(rng))};
        scene.points.push_back(p);
        if (p.z < 1.2)
        {
            low.push_back({p.x, p.y});
        }
    }
    scene.footprint = trimmedFootprint(low, FitParams{}).value();
    return scene;
}

double yawOf(const Placement & pose)
{
    return std::atan2(pose.rotation[3], pose.rotation[0]);
}

TEST(ModelMatch, PicksTheStepLadderAmongOthersOfItsHeight)
{
    const std::vector<LibraryModel> library{
        stepLadder("step5", R"({"steps":5})", 5, 1.4),
        stepLadder("step6", R"({"steps":6})", 6, 1.4),
        stepLadder("step4_tall", R"({"steps":4})", 4, 1.8)};
    const double yaw = 30.0 * std::numbers::pi / 180.0;
    // In front of the treads (the model's -x), 3 m away, 1 m up.
    const Vec origin{2.0 - (3.0 * std::cos(yaw)), 1.0 - (3.0 * std::sin(yaw)), 1.0};
    const Scene scene = see(library[0], rotationZ(yaw), 2.0, 1.0, origin);
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_EQ(got.model, "step5") << got.reason;
    EXPECT_LT(got.ranked.front().error_m, 0.01);
    EXPECT_GT(got.margin_m, 0.01);
    // The treads face the camera: the heading is the true one, not a half turn off.
    EXPECT_NEAR(
        std::remainder(yawOf(got.ranked.front().pose) - yaw, 2.0 * std::numbers::pi), 0.0, 0.05);
    EXPECT_NEAR(got.ranked.front().pose.translation[0], 2.0, 0.05);
}

TEST(ModelMatch, TheLabelFacesAwayFromTheModelsMiddleAlongItsThinSide)
{
    // step_alu_5's label box: on a rear leg's side face, thin along y, on the -y side.
    const LabelFace face =
        labelFace({0.176, -0.241, 0.806}, {0.084, 0.006, 0.103}, {0.02, 0.0, 0.71});
    EXPECT_NEAR(face.centre.x, 0.218, 1e-3);
    EXPECT_NEAR(face.centre.y, -0.238, 1e-3);
    EXPECT_NEAR(face.centre.z, 0.8575, 1e-3);
    EXPECT_FLOAT_EQ(face.normal.x, 0.0F);
    EXPECT_FLOAT_EQ(face.normal.y, -1.0F);
    EXPECT_FLOAT_EQ(face.normal.z, 0.0F);
    // Thin along x on the +x side.
    const LabelFace front = labelFace({0.225, -0.42, 0.97}, {0.005, 0.09, 0.1}, {0.0, 0.0, 0.9});
    EXPECT_FLOAT_EQ(front.normal.x, 1.0F);
}

TEST(ModelMatch, TheNamedModelsLabelIsPlacedInTheMap)
{
    std::vector<LibraryModel> library{
        stepLadder("step5", R"({"steps":5})", 5, 1.4),
        stepLadder("step6", R"({"steps":6})", 6, 1.4)};
    library[0].label = LabelFace{
        .centre = {.x = 0.2F, .y = -0.25F, .z = 0.85F},
        .normal = {.x = 0.0F, .y = -1.0F, .z = 0.0F}};
    const double yaw = 30.0 * std::numbers::pi / 180.0;
    const Vec origin{2.0 - (3.0 * std::cos(yaw)), 1.0 - (3.0 * std::sin(yaw)), 1.0};
    const Scene scene = see(library[0], rotationZ(yaw), 2.0, 1.0, origin);
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    ASSERT_EQ(got.model, "step5") << got.reason;
    ASSERT_TRUE(got.label.has_value());
    // The truth: turned by yaw about z, moved to (2, 1).
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    EXPECT_NEAR(checked(got.label).centre.x, 2.0 + (c * 0.2) - (s * -0.25), 0.03);  // 3 cm
    EXPECT_NEAR(checked(got.label).centre.y, 1.0 + (s * 0.2) + (c * -0.25), 0.03);
    EXPECT_NEAR(checked(got.label).centre.z, 0.85, 0.03);
    EXPECT_NEAR(checked(got.label).normal.x, s, 0.05);
    EXPECT_NEAR(checked(got.label).normal.y, -c, 0.05);
    // A model without a label gives none.
    library[0].label.reset();
    const auto plain =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(plain.has_value());
    const ModelMatch & bare = checked(plain);
    EXPECT_FALSE(bare.label.has_value());
}

TEST(ModelMatch, NamesNoModelSeenFromOnePlace)
{
    // One place sees part of a ladder: a shorter model of the same rungs could explain it.
    const std::vector<LibraryModel> library{
        stepLadder("step5", R"({"steps":5})", 5, 1.4),
        stepLadder("step6", R"({"steps":6})", 6, 1.4)};
    const Scene scene = see(library[0], rotationZ(0.2), 0.0, 0.0, {-3.0, -0.5, 1.0}, true);
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_TRUE(got.model.empty());
    EXPECT_NE(got.reason.find("place"), std::string::npos) << got.reason;
}

TEST(ModelMatch, NamesNoModelWhenOneWithOtherFactsFitsAlike)
{
    const std::vector<LibraryModel> library{
        stepLadder("alu", R"({"material":"aluminium"})", 5, 1.4),
        stepLadder("wood", R"({"material":"holz"})", 5, 1.4)};
    const Scene scene = see(library[0], rotationZ(0.3), 0.0, 0.0, {-3.0, -1.0, 1.0});
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_TRUE(got.model.empty());
    EXPECT_NE(got.reason.find("nearly as well"), std::string::npos) << got.reason;
}

TEST(ModelMatch, NamesAModelWhenItsTwinHasTheSameFacts)
{
    const std::vector<LibraryModel> library{
        stepLadder("step5", R"({"steps":5})", 5, 1.4),
        stepLadder("step5_dirty_label", R"({"steps":5})", 5, 1.4),
        stepLadder("step6", R"({"steps":6})", 6, 1.4)};
    const Scene scene = see(library[0], rotationZ(-0.5), 1.0, 0.0, {-2.0, 1.0, 1.0});
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_FALSE(got.model.empty()) << got.reason;
    EXPECT_GT(got.margin_m, 0.01);
}

TEST(ModelMatch, NamesNoModelWhenNoneFits)
{
    const std::vector<LibraryModel> library{stepLadder("step5", R"({"steps":5})", 5, 1.4)};
    // A crate: a cube's faces, 1 m.
    std::vector<Point3> crate;
    for (int i = 0; i <= 50; ++i)
    {
        const double a = i * 0.02;
        for (int j = 0; j <= 50; ++j)
        {
            const double b = j * 0.02;
            crate.push_back({.x = 0.0F, .y = static_cast<float>(a), .z = static_cast<float>(b)});
            crate.push_back({.x = static_cast<float>(a), .y = 0.0F, .z = static_cast<float>(b)});
            crate.push_back({.x = static_cast<float>(a), .y = static_cast<float>(b), .z = 1.0F});
        }
    }
    const Footprint footprint{.x = 0.5, .y = 0.5, .length = 1.0, .width = 1.0, .yaw = 0.0};
    const auto match = matchModel(
        crate,
        std::vector<ViewCone>{
            coneAt({-2.0, -2.0, 1.5}, 0.5, 0.5), coneAt({-2.0, 3.0, 1.5}, 0.5, 0.5)},
        footprint,
        0.0,
        false,
        library,
        MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_TRUE(got.model.empty());
    EXPECT_NE(got.reason.find("no model fits"), std::string::npos) << got.reason;
}

TEST(ModelMatch, FitsALeaningLadderTiltedTowardsAWall)
{
    const std::vector<LibraryModel> library{
        leaningLadder("lean10", 10, 3.0),
        leaningLadder("lean8", 8, 2.4),
        stepLadder("step6", R"({"steps":6})", 6, 1.8)};
    const double yaw = 1.0;
    const Mat rotation = times(rotationZ(yaw), rotationY(17.0 * std::numbers::pi / 180.0));
    const Scene scene =
        see(library[0],
            rotation,
            3.0,
            -1.0,
            {3.0 - (3.0 * std::cos(yaw)), -1.0 - (3.0 * std::sin(yaw)), 1.2});
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, false, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_EQ(got.model, "lean10") << got.reason;
    EXPECT_LT(got.ranked.front().error_m, 0.015);
}

TEST(ModelMatch, FitsALyingLadderOnItsSide)
{
    const std::vector<LibraryModel> library{
        leaningLadder("lean10", 10, 3.0), leaningLadder("lean8", 8, 2.4)};
    const Mat rotation = times(rotationZ(0.4), rotationY(std::numbers::pi / 2.0));
    const Scene scene = see(library[0], rotation, 0.0, 0.0, {-1.0, -3.0, 1.5});
    const auto match =
        matchModel(scene.points, scene.views, scene.footprint, 0.0, true, library, MatchParams{});
    ASSERT_TRUE(match.has_value());
    const ModelMatch & got = checked(match);
    EXPECT_EQ(got.model, "lean10") << got.reason;
}

TEST(ModelMatch, TooFewPointsGiveNoMatch)
{
    const std::vector<LibraryModel> library{stepLadder("step5", R"({"steps":5})", 5, 1.4)};
    const std::vector<Point3> few(50, Point3{.x = 1.0F, .y = 1.0F, .z = 1.0F});
    EXPECT_FALSE(matchModel(few, {}, Footprint{}, 0.0, false, library, MatchParams{}).has_value());
    EXPECT_FALSE(
        matchModel(library[0].points, {}, Footprint{}, 0.0, false, {}, MatchParams{}).has_value());
}

void writePly(const std::filesystem::path & path, const LibraryModel & model)
{
    std::ofstream out(path, std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\nelement vertex " << model.points.size()
        << "\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\n"
           "property float ny\nproperty float nz\nend_header\n";
    for (std::size_t i = 0; i < model.points.size(); ++i)
    {
        const std::array<float, 6> row{
            model.points[i].x,
            model.points[i].y,
            model.points[i].z,
            model.normals[i].x,
            model.normals[i].y,
            model.normals[i].z};
        const auto bytes = std::bit_cast<std::array<char, sizeof(row)>>(row);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
}

TEST(ModelMatch, ReadsTheLibrarysSoundModelsWithASurface)
{
    const auto dir = std::filesystem::temp_directory_path() / "sighthound_model_match_test";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const LibraryModel step = stepLadder("step5", "", 5, 1.4);
    writePly(dir / "step5.surface.ply", step);
    std::ofstream(dir / "step5.json")
        << R"({"name": "step5", "type": "stehleiter", "surface": "step5.surface.ply",)"
        << R"( "facts": {"steps": 5}, "defects": []})";
    std::ofstream(dir / "step5_bent.json")
        << R"({"name": "step5_bent", "surface": "step5.surface.ply", "defects": ["step_bent"]})";
    std::ofstream(dir / "old.json") << R"({"name": "old", "defects": []})";
    std::vector<std::string> skipped;
    const auto library = loadLibrary(dir, MatchParams{}.voxel_m, MatchParams{}.reach_m, skipped);
    ASSERT_EQ(library.size(), 1U);
    EXPECT_EQ(library[0].name, "step5");
    EXPECT_EQ(library[0].type, "stehleiter");
    EXPECT_EQ(library[0].facts, R"({"steps":5})");
    EXPECT_EQ(library[0].points.size(), step.points.size());
    ASSERT_EQ(skipped.size(), 1U);
    EXPECT_NE(skipped[0].find("old: no surface sample"), std::string::npos);
    std::filesystem::remove_all(dir);
}

TEST(ModelMatch, ValidateRefusesAnOutOfRangeThreshold)
{
    EXPECT_NO_THROW(validate(MatchParams{}));
    MatchParams bad;
    bad.trim = 0.95;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = MatchParams{};
    bad.pair_end_m = 0.5;
    EXPECT_THROW(validate(bad), std::invalid_argument);
}

}  // namespace
}  // namespace sighthound_perception
