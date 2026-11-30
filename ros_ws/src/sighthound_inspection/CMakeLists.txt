cmake_minimum_required(VERSION 3.16)
project(sighthound_inspection)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs objdetect aruco)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sighthound_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The label codes, the evidence store, a frame's evidence and the image index, free of ROS so they
# test alone.
add_library(inspection_core
  src/evidence.cpp src/frame_evidence.cpp src/image_index.cpp src/index_keeper.cpp src/markers.cpp)
sighthound_target_defaults(inspection_core)
target_link_libraries(inspection_core PUBLIC
  opencv_core opencv_imgproc opencv_imgcodecs opencv_objdetect opencv_aruco tf2::tf2
  nlohmann_json::nlohmann_json)

add_executable(evidence_recorder src/evidence_recorder_node.cpp src/ladder_box.cpp)
sighthound_target_defaults(evidence_recorder)
target_link_libraries(evidence_recorder PUBLIC
  inspection_core
  opencv_imgcodecs
  cv_bridge::cv_bridge
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS inspection_core EXPORT export_${PROJECT_NAME} DESTINATION lib)
install(TARGETS evidence_recorder DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_markers test/test_markers.cpp)
  target_link_libraries(test_markers inspection_core)
  ament_add_gtest(test_evidence test/test_evidence.cpp)
  target_link_libraries(test_evidence inspection_core)
  ament_add_gtest(test_frame_evidence test/test_frame_evidence.cpp)
  target_link_libraries(test_frame_evidence inspection_core)
  ament_add_gtest(test_index_keeper test/test_index_keeper.cpp)
  target_link_libraries(test_index_keeper inspection_core)
  sighthound_add_lint_tests()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV nlohmann_json)
ament_package()
