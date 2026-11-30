/**
 * @file test_index_keeper.cpp
 * @brief The flags a ladder's state turns into, found.json written only when the list changed, and
 *        an image index rewritten only for a ladder whose state moved.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_inspection/index_keeper.hpp"

namespace sighthound_inspection
{
namespace
{

TEST(LadderFlags, ConvergedPlainLadderHasNone)
{
    EXPECT_TRUE(flagsOf({}).empty());
}

TEST(LadderFlags, EveryFlagInTheReviewsOrder)
{
    const std::vector<std::string> expected{
        "lying",
        "not_confirmed",
        "possibly_two",
        "fit_not_converged",
        "height_lower_bound",
        "one_viewpoint"};
    EXPECT_EQ(
        flagsOf(
            {.lying = true,
             .not_confirmed = true,
             .possibly_two = true,
             .converged = false,
             .height_is_lower_bound = true,
             .one_viewpoint = true}),
        expected);
}

TEST(LadderFlags, NotConvergedAloneIsOneFlag)
{
    EXPECT_EQ(flagsOf({.converged = false}), std::vector<std::string>{"fit_not_converged"});
}

class IndexKeeperTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        root_ = std::filesystem::temp_directory_path()
                / ("index_keeper_"
                   + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(root_ / "L1");
    }

    void TearDown() override
    {
        std::filesystem::remove_all(root_);
    }

    static LadderEntry entry(double x)
    {
        LadderEntry e;
        e.id = "L1";
        e.box.centre_m = {x, 0.0, 1.0};
        e.box.size_m = {0.5, 0.4, 2.0};
        return e;
    }

    std::filesystem::path root_;
    IndexRule rule_;
};

TEST_F(IndexKeeperTest, FoundIsWrittenOnlyWhenTheListChanged)
{
    IndexKeeper keeper(root_, rule_, 0.05, 0.05);
    ASSERT_FALSE(keeper.writeFound({entry(0.0)}).has_value());
    const auto first = std::filesystem::last_write_time(root_ / "found.json");
    std::filesystem::last_write_time(root_ / "found.json", first - std::chrono::hours(1));
    const auto old = std::filesystem::last_write_time(root_ / "found.json");
    ASSERT_FALSE(keeper.writeFound({entry(0.0)}).has_value());
    EXPECT_EQ(std::filesystem::last_write_time(root_ / "found.json"), old);
    ASSERT_FALSE(keeper.writeFound({entry(1.0)}).has_value());
    EXPECT_NE(std::filesystem::last_write_time(root_ / "found.json"), old);
    std::ifstream in(root_ / "found.json");
    const nlohmann::json found = nlohmann::json::parse(in);
    EXPECT_EQ(found.at("objects").at(0).at("id"), "L1");
    EXPECT_EQ(found.at("objects").at(0).at("pose").at(0), 1.0);
}

TEST_F(IndexKeeperTest, IndexOfALadderNotOnTheListIsRefused)
{
    IndexKeeper keeper(root_, rule_, 0.05, 0.05);
    const auto error = keeper.writeIndex("L1", [](const std::string &) { return std::nullopt; });
    ASSERT_TRUE(error.has_value());
    EXPECT_NE(error->find("not on /ladders"), std::string::npos);
}

TEST_F(IndexKeeperTest, IndexIsRewrittenOnlyWhenTheLadderMoved)
{
    IndexKeeper keeper(root_, rule_, 0.05, 0.05);
    LadderEntry now = entry(0.0);
    const IndexKeeper::NewestBox newest = [&now](const std::string &) {
        return std::optional<LadderBox>(now.box);
    };
    ASSERT_FALSE(keeper.writeIndex("L1", newest).has_value());
    ASSERT_TRUE(std::filesystem::exists(root_ / "L1" / "index.json"));
    EXPECT_TRUE(keeper.refreshIndexes({now}, newest).empty());
    now.box.flags.emplace_back("lying");
    const auto results = keeper.refreshIndexes({now}, newest);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].ladder_id, "L1");
    EXPECT_FALSE(results[0].error.has_value());
    EXPECT_TRUE(keeper.refreshIndexes({now}, newest).empty());
}

TEST_F(IndexKeeperTest, LadderWithoutAnIndexIsNotRefreshed)
{
    IndexKeeper keeper(root_, rule_, 0.05, 0.05);
    const auto newest = [](const std::string &) {
        return std::nullopt;
    };
    EXPECT_TRUE(keeper.refreshIndexes({entry(0.0)}, newest).empty());
}

}  // namespace
}  // namespace sighthound_inspection
