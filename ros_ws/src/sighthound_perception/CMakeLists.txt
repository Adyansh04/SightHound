cmake_minimum_required(VERSION 3.16)
project(sighthound_perception)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(canopy_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sam3_inference_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sighthound_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)

# Ladder ids, the standoff and stance rules, the lidar's depth image, masked depth, the local fit and
# the shape match against the asset library, free of ROS so they test alone.
add_library(perception_core
  src/cost_grid.cpp src/floor_obstacles.cpp src/footprint.cpp src/icp.cpp src/image_view.cpp src/keepout.cpp
  src/ladder_fit.cpp src/ladder_index.cpp src/lidar_depth.cpp src/masked_view.cpp
  src/match_params.cpp src/model_library.cpp src/model_match.cpp src/reach.cpp src/semantic_mask.cpp
  src/stance.cpp src/viewpoints.cpp src/voxel_grid.cpp)
sighthound_target_defaults(perception_core)
target_link_libraries(perception_core PUBLIC opencv_core opencv_imgproc PRIVATE nlohmann_json::nlohmann_json)

# What touches messages but not nodes: the ladder entries, the book behind /ladders, the plan of
# stations and the index node's parameters.
add_library(perception_ros
  src/ladder_book.cpp src/ladder_index_params.cpp src/ladder_msgs.cpp src/viewpoint_plan.cpp)
sighthound_target_defaults(perception_ros)
target_link_libraries(perception_ros PUBLIC
  perception_core
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${canopy_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
)

add_executable(ladder_index src/ladder_index_node.cpp)
sighthound_target_defaults(ladder_index)
target_link_libraries(ladder_index PUBLIC
  perception_ros
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${canopy_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
)

add_executable(ladder_localizer src/ladder_localizer_node.cpp)
sighthound_target_defaults(ladder_localizer)
target_link_libraries(ladder_localizer PUBLIC
  perception_ros
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
  ${sam3_inference_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
)

add_executable(lidar_depth src/lidar_depth_node.cpp)
sighthound_target_defaults(lidar_depth)
target_link_libraries(lidar_depth PUBLIC
  perception_core
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

add_executable(floor_obstacles src/floor_obstacles_node.cpp)
sighthound_target_defaults(floor_obstacles)
target_link_libraries(floor_obstacles PUBLIC
  perception_core
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

add_executable(semantic_masks src/semantic_masks_node.cpp)
sighthound_target_defaults(semantic_masks)
target_link_libraries(semantic_masks PUBLIC
  perception_core
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${sam3_inference_msgs_TARGETS}
  ${vision_msgs_TARGETS}
)

install(TARGETS ladder_index ladder_localizer lidar_depth floor_obstacles semantic_masks
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ladder_index test/test_ladder_index.cpp)
  target_link_libraries(test_ladder_index perception_core)
  ament_add_gtest(test_support test/test_support.cpp)
  target_link_libraries(test_support perception_core)
  ament_add_gtest(test_footprint test/test_footprint.cpp)
  target_link_libraries(test_footprint perception_core)
  ament_add_gtest(test_icp test/test_icp.cpp)
  target_link_libraries(test_icp perception_core)
  ament_add_gtest(test_model_library test/test_model_library.cpp)
  target_link_libraries(test_model_library perception_core)
  ament_add_gtest(test_ladder_book test/test_ladder_book.cpp)
  target_link_libraries(test_ladder_book perception_ros)
  ament_add_gtest(test_viewpoint_plan test/test_viewpoint_plan.cpp)
  target_link_libraries(test_viewpoint_plan perception_ros)
  ament_add_gtest(test_lidar_depth test/test_lidar_depth.cpp)
  ament_add_gtest(test_stance test/test_stance.cpp)
  ament_add_gtest(test_ladder_fit test/test_ladder_fit.cpp)
  target_link_libraries(test_ladder_fit perception_core)
  ament_add_gtest(test_model_match test/test_model_match.cpp)
  target_link_libraries(test_model_match perception_core)
  # Offline check of the shape match on saved clouds; built with the tests, not installed.
  add_executable(match_clouds tools/match_clouds.cpp)
  sighthound_target_defaults(match_clouds)
  target_link_libraries(match_clouds perception_core nlohmann_json::nlohmann_json)
  ament_add_gtest(test_masked_view test/test_masked_view.cpp)
  target_link_libraries(test_masked_view perception_core)
  ament_add_gtest(test_viewpoints test/test_viewpoints.cpp)
  target_link_libraries(test_viewpoints perception_core)
  ament_add_gtest(test_semantic_mask test/test_semantic_mask.cpp)
  target_link_libraries(test_semantic_mask perception_core)
  ament_add_gtest(test_floor_obstacles test/test_floor_obstacles.cpp)
  target_link_libraries(test_floor_obstacles perception_core)
  ament_add_gtest(test_keepout test/test_keepout.cpp)
  target_link_libraries(test_keepout perception_core)
  target_link_libraries(test_stance perception_core)
  target_link_libraries(test_lidar_depth perception_core)
  sighthound_add_lint_tests()
endif()

ament_package()
