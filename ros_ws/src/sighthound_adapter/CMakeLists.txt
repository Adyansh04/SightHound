cmake_minimum_required(VERSION 3.16)
project(sighthound_adapter)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sighthound_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_api REQUIRED)
find_package(unitree_go REQUIRED)

# The adapter's rules, free of ROS so they test alone: the sport API's limits and ramps, the
# parameters, the command watchdog, the remote's latch, the request ids, the posture ramp.
add_library(adapter_core
  src/adapter_config.cpp
  src/imu_still_check.cpp
  src/posture_ramp.cpp
  src/remote_latch.cpp
  src/request_book.cpp
  src/sport_logic.cpp
  src/velocity_command.cpp
)
sighthound_target_defaults(adapter_core)

# The robot's messages as standard ones; needs the message types, not rclcpp.
add_library(robot_state src/robot_state.cpp)
sighthound_target_defaults(robot_state)
target_link_libraries(robot_state PUBLIC
  adapter_core
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${unitree_go_TARGETS}
)

add_executable(adapter src/adapter_node.cpp)
sighthound_target_defaults(adapter)
target_link_libraries(adapter PRIVATE
  adapter_core
  robot_state
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${unitree_api_TARGETS}
  ${unitree_go_TARGETS}
)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS adapter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_sport_logic test/test_sport_logic.cpp)
  target_link_libraries(test_sport_logic adapter_core)
  ament_add_gmock(test_adapter_parts test/test_adapter_parts.cpp)
  target_link_libraries(test_adapter_parts adapter_core)
  ament_add_gmock(test_robot_state test/test_robot_state.cpp)
  target_link_libraries(test_robot_state robot_state)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_parameter_defaults test/test_parameter_defaults.py)
  sighthound_add_lint_tests()
endif()

ament_package()
