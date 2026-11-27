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

# The sport API's rules, free of ROS so they test alone.
add_library(sport_logic src/sport_logic.cpp)
sighthound_target_defaults(sport_logic)

add_executable(adapter src/adapter_node.cpp)
sighthound_target_defaults(adapter)
target_link_libraries(adapter PUBLIC
  sport_logic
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

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS sport_logic EXPORT export_${PROJECT_NAME} DESTINATION lib)
install(TARGETS adapter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_sport_logic test/test_sport_logic.cpp)
  target_link_libraries(test_sport_logic sport_logic)
  sighthound_add_lint_tests()
endif()

ament_export_targets(export_${PROJECT_NAME})
ament_package()
