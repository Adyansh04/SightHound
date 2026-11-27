/**
 * @file sighthound_bt_node_model_main.cpp
 * @brief Writes the Groot2 palette for every leaf this package registers.
 *
 * Groot2 needs this model to offer nodes for editing; the Groot2Publisher only lets it watch.
 * Writes to the path given as the first argument, else to stdout:
 *
 *   ros2 run sighthound_orchestration sighthound_bt_node_model \
 *     src/sighthound_orchestration/trees/sighthound_orchestration_nodes.xml
 */

#include <behaviortree_cpp/bt_factory.h>

#include <fstream>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "sighthound_orchestration/registration.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"

int main(int argc, char ** argv)
{
    // Only because the leaf builders take a node; registration never uses it.
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("sighthound_bt_node_model");

    BT::BehaviorTreeFactory factory;
    const sighthound_orchestration::RosContext context{
        .node = node, .stop = nullptr, .pause = nullptr};
    sighthound_orchestration::registerSkillNodes(factory, context);

    const std::string models = sighthound_orchestration::nodeModelXml(factory);

    if (argc > 1)
    {
        std::ofstream out(argv[1]);
        if (!out)
        {
            std::cerr << "cannot write " << argv[1] << "\n";
            rclcpp::shutdown();
            return 1;
        }
        out << models;
    }
    else
    {
        std::cout << models;
    }

    rclcpp::shutdown();
    return 0;
}
