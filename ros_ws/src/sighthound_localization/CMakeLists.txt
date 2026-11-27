cmake_minimum_required(VERSION 3.16)
project(sighthound_localization)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Frame and staleness math, free of ROS so it tests without a node or DDS.
add_library(odom_math src/odom_math.cpp)
sighthound_target_defaults(odom_math)

add_library(odometry_publisher_node src/odometry_publisher_node.cpp)
sighthound_target_defaults(odometry_publisher_node)
target_link_libraries(odometry_publisher_node PUBLIC
  odom_math
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
)

# The cloud conversion, node-free so it tests on synthetic clouds.
add_library(lidar_cloud src/lidar_cloud.cpp)
sighthound_target_defaults(lidar_cloud)
target_link_libraries(lidar_cloud PUBLIC ${sensor_msgs_TARGETS})

add_executable(odometry_publisher src/odometry_publisher_main.cpp)
sighthound_target_defaults(odometry_publisher)
target_link_libraries(odometry_publisher PUBLIC odometry_publisher_node)

add_executable(lidar_front_end src/lidar_front_end_node.cpp)
sighthound_target_defaults(lidar_front_end)
target_link_libraries(lidar_front_end PUBLIC lidar_cloud rclcpp::rclcpp tf2_ros::tf2_ros)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS odom_math lidar_cloud odometry_publisher_node
  EXPORT export_${PROJECT_NAME} DESTINATION lib)
install(TARGETS odometry_publisher lidar_front_end DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_odom_math test/test_odom_math.cpp)
  target_link_libraries(test_odom_math odom_math)
  ament_add_gmock(test_lidar_cloud test/test_lidar_cloud.cpp)
  target_link_libraries(test_lidar_cloud lidar_cloud)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_fast_lio_extrinsic test/test_fast_lio_extrinsic.py)
  sighthound_add_lint_tests()
endif()

ament_export_targets(export_${PROJECT_NAME})
ament_package()
