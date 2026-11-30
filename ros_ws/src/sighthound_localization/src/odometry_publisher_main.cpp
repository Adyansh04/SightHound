/**
 * @file odometry_publisher_main.cpp
 * @brief Entry point for the odom -> base publisher.
 */
#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "sighthound_localization/odometry_publisher_node.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::executors::SingleThreadedExecutor executor;
        auto node =
            std::make_shared<sighthound_localization::OdometryPublisher>(rclcpp::NodeOptions());
        if (!node->bringUp())
        {
            // A live process that publishes no odometry would leave Nav2 waiting without a cause.
            RCLCPP_ERROR(
                rclcpp::get_logger("odometry_publisher"), "Autostart failed; see the errors above");
            rclcpp::shutdown();
            return 1;
        }
        executor.add_node(node->get_node_base_interface());
        executor.spin();
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("odometry_publisher"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
