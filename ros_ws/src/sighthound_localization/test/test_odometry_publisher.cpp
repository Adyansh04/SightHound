/**
 * @file test_odometry_publisher.cpp
 * @brief The node's start-up: a refused configuration must not leave a half-started node.
 */

#include <gtest/gtest.h>

#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "sighthound_localization/odometry_publisher_node.hpp"

namespace sighthound_localization
{
namespace
{
class OdometryPublisherTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }

    static rclcpp::NodeOptions options(const std::vector<rclcpp::Parameter> & parameters)
    {
        rclcpp::NodeOptions node_options;
        node_options.parameter_overrides(parameters);
        return node_options;
    }
};

TEST_F(OdometryPublisherTest, WithoutAutostartTheNodeIsLeftToTheLifecycleManager)
{
    OdometryPublisher node(options({}));
    EXPECT_TRUE(node.bringUp());
    EXPECT_EQ(node.get_current_state().label(), "unconfigured");
}

TEST_F(OdometryPublisherTest, AutostartActivatesAConfigurableNode)
{
    OdometryPublisher node(options({{"autostart", true}, {"odometry_source", "ground_truth"}}));
    EXPECT_TRUE(node.bringUp());
    EXPECT_EQ(node.get_current_state().label(), "active");
}

TEST_F(OdometryPublisherTest, AutostartFailsOnAnUnknownSource)
{
    OdometryPublisher node(options({{"autostart", true}, {"odometry_source", "gps"}}));
    EXPECT_FALSE(node.bringUp());
}

TEST_F(OdometryPublisherTest, AutostartFailsOnATimeoutThatCouldNeverTrip)
{
    OdometryPublisher node(options({{"autostart", true}, {"source_timeout_ms", 0.0}}));
    EXPECT_FALSE(node.bringUp());
    OdometryPublisher nan_node(options(
        {{"autostart", true}, {"wall_timeout_ms", std::numeric_limits<double>::quiet_NaN()}}));
    EXPECT_FALSE(nan_node.bringUp());
}

}  // namespace
}  // namespace sighthound_localization
