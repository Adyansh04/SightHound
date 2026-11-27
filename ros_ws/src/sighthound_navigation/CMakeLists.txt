cmake_minimum_required(VERSION 3.16)
project(sighthound_navigation)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The rule for a goal close behind, free of ROS so it tests alone.
add_library(goal_behind src/goal_behind.cpp)
sighthound_target_defaults(goal_behind)
set_target_properties(goal_behind PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Nav2's bt_navigator loads it by name (nav2_params.yaml, plugin_lib_names).
add_library(sighthound_is_goal_behind_bt_node SHARED src/is_goal_behind_condition.cpp)
sighthound_target_defaults(sighthound_is_goal_behind_bt_node)
target_compile_definitions(sighthound_is_goal_behind_bt_node PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(sighthound_is_goal_behind_bt_node PUBLIC
  goal_behind
  behaviortree_cpp::behaviortree_cpp
  nav2_util::nav2_util_core
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
)
# nav2_behavior_tree exports include directories, not targets.
target_include_directories(sighthound_is_goal_behind_bt_node PUBLIC
  ${nav2_behavior_tree_INCLUDE_DIRS}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch maps rviz DESTINATION share/${PROJECT_NAME})
install(TARGETS goal_behind sighthound_is_goal_behind_bt_node DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_goal_behind test/test_goal_behind.cpp)
  target_link_libraries(test_goal_behind goal_behind)
  sighthound_add_lint_tests()
endif()

ament_package()
