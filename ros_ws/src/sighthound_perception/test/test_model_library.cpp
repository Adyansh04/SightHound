/**
 * @file test_model_library.cpp
 * @brief Reading the asset library with files that are short, huge, wrong-typed or repeated.
 */

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <ios>
#include <string>
#include <vector>

#include "sighthound_perception/model_library.hpp"

namespace sighthound_perception
{
namespace
{

void writePly(const std::filesystem::path & path, std::size_t declared, std::size_t written)
{
    std::ofstream out(path, std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\nelement vertex " << declared
        << "\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\n"
           "property float ny\nproperty float nz\nend_header\n";
    for (std::size_t i = 0; i < written; ++i)
    {
        const std::array<float, 6> row{static_cast<float>(i) * 0.01F, 0.0F, 0.5F, 0.0F, 0.0F, 1.0F};
        const auto bytes = std::bit_cast<std::array<char, sizeof(row)>>(row);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
}

struct Folder
{
    std::filesystem::path dir = std::filesystem::temp_directory_path() / "sighthound_library_test";
    Folder()
    {
        std::filesystem::remove_all(dir);
        std::filesystem::create_directories(dir);
    }
    ~Folder()
    {
        std::filesystem::remove_all(dir);
    }
    Folder(const Folder &) = delete;
    Folder & operator=(const Folder &) = delete;
};

TEST(ReadSurfacePly, RefusesATruncatedFileAndAHugeCountWithoutAllocatingIt)
{
    const Folder folder;
    std::vector<Point3> points;
    std::vector<Point3> normals;
    writePly(folder.dir / "ok.ply", 10, 10);
    EXPECT_TRUE(readSurfacePly(folder.dir / "ok.ply", points, normals));
    EXPECT_EQ(points.size(), 10U);
    writePly(folder.dir / "short.ply", 10, 4);
    EXPECT_FALSE(readSurfacePly(folder.dir / "short.ply", points, normals));
    // 4e9 vertices of 24 bytes would be 96 GB.
    writePly(folder.dir / "huge.ply", 4'000'000'000ULL, 3);
    EXPECT_FALSE(readSurfacePly(folder.dir / "huge.ply", points, normals));
    // Twenty digits overflow a 64-bit count.
    std::ofstream(folder.dir / "digits.ply") << "ply\nformat binary_little_endian 1.0\nelement "
                                                "vertex 99999999999999999999\nend_header\n";
    EXPECT_FALSE(readSurfacePly(folder.dir / "digits.ply", points, normals));
    EXPECT_FALSE(readSurfacePly(folder.dir / "missing.ply", points, normals));
}

TEST(ReadSurfacePly, RefusesANonFinitePoint)
{
    const Folder folder;
    std::ofstream out(folder.dir / "nan.ply", std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty float x\n"
           "property float y\nproperty float z\nproperty float nx\nproperty float ny\n"
           "property float nz\nend_header\n";
    const std::array<float, 6> row{std::bit_cast<float>(0x7fc00000U), 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
    const auto bytes = std::bit_cast<std::array<char, sizeof(row)>>(row);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out.close();
    std::vector<Point3> points;
    std::vector<Point3> normals;
    EXPECT_FALSE(readSurfacePly(folder.dir / "nan.ply", points, normals));
}

TEST(LoadLibrary, SkipsAWrongTypedManifestAndARepeatedNameAndKeepsTheRest)
{
    const Folder folder;
    writePly(folder.dir / "a.ply", 600, 600);
    std::ofstream(folder.dir / "a.json") << R"({"name": "a", "surface": "a.ply", "facts": {}})";
    // "type" is a number, "name" a list: json::type_error from value(), which must not escape.
    std::ofstream(folder.dir / "b.json")
        << R"({"name": "b", "type": 5, "surface": "a.ply", "facts": {}})";
    std::ofstream(folder.dir / "c.json") << R"({"name": ["c"], "surface": "a.ply"})";
    // The same name as a: decide() would find the first for both.
    std::ofstream(folder.dir / "d.json") << R"({"name": "a", "surface": "a.ply"})";
    std::ofstream(folder.dir / "e.json") << "[1, 2]";
    std::vector<std::string> skipped;
    const auto library = loadLibrary(folder.dir, 0.025, 0.2, skipped);
    ASSERT_EQ(library.size(), 1U);
    EXPECT_EQ(library[0].name, "a");
    EXPECT_EQ(skipped.size(), 4U);
}

}  // namespace
}  // namespace sighthound_perception
