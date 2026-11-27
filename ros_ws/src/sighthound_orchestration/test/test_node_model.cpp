/**
 * @file test_node_model.cpp
 * @brief The checked-in Groot2 palette still matches what the code registers.
 *
 * A stale palette offers tree authors ports and leaves that no longer exist.
 */

#include <behaviortree_cpp/bt_factory.h>
#include <gmock/gmock.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "sighthound_orchestration/registration.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"

TEST(NodeModel, TheCheckedInPaletteMatchesTheRegisteredNodes)
{
    auto node = std::make_shared<rclcpp::Node>("test_node_model");
    BT::BehaviorTreeFactory factory;
    const sighthound_orchestration::RosContext context{node};
    sighthound_orchestration::registerSkillNodes(factory, context);

    const std::filesystem::path model_file =
        std::filesystem::path(SIGHTHOUND_TREES_DIR) / "sighthound_orchestration_nodes.xml";
    ASSERT_TRUE(std::filesystem::exists(model_file))
        << model_file << " is missing. Generate it:\n"
        << "  ros2 run sighthound_orchestration sighthound_bt_node_model "
        << "src/sighthound_orchestration/trees/sighthound_orchestration_nodes.xml";

    std::ifstream in(model_file);
    const std::string on_disk{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};

    EXPECT_EQ(on_disk, sighthound_orchestration::nodeModelXml(factory))
        << "the Groot2 palette has drifted. Regenerate it:\n"
        << "  ros2 run sighthound_orchestration sighthound_bt_node_model "
        << "src/sighthound_orchestration/trees/sighthound_orchestration_nodes.xml";
}

int main(int argc, char ** argv)
{
    // No other thread exists yet.
    // NOLINTNEXTLINE(concurrency-mt-unsafe)
    setenv("ROS_DOMAIN_ID", "79", 1);  // NOLINT(misc-include-cleaner): POSIX setenv, in <cstdlib>
    ::testing::InitGoogleMock(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
