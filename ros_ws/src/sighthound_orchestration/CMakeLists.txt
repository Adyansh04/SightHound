cmake_minimum_required(VERSION 3.16)
project(sighthound_orchestration)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/sighthound_common.cmake)

# --- dependencies ----------------------------------------------------------

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
# v4, the same libbehaviortree_cpp Nav2's navigator links, so leaves here and Nav2's share it.
find_package(behaviortree_cpp REQUIRED)
find_package(canopy_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nervros_interfaces REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sighthound_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

# --- libraries -------------------------------------------------------------

# What a planner may ask for and whether a mission is allowed to run. No ROS and no leaves, so its
# tests run in milliseconds and a service thread can share it with the mission thread.
add_library(sighthound_mission_validation
  src/catalog.cpp
  src/macro_library.cpp
  src/mission_args.cpp
  src/mission_checker.cpp
  src/mission_validator.cpp
  src/sha256.cpp
  src/xml_canonical.cpp
)
sighthound_target_defaults(sighthound_mission_validation)
target_link_libraries(sighthound_mission_validation PUBLIC
  behaviortree_cpp::behaviortree_cpp
  OpenSSL::Crypto
  tinyxml2::tinyxml2
  yaml-cpp
)

add_library(sighthound_bt_nodes
  src/port_types.cpp
  src/registration.cpp
  src/service_leaf.cpp
  src/skills/clear_costmaps.cpp
  src/skills/ladder_leaves.cpp
  src/skills/motion_leaves.cpp
  src/skills/navigate_to_pose.cpp
  src/skills/set_posture.cpp
  src/skills/wait.cpp
  src/skills/wait_for_queues.cpp
  src/skills/world_model_leaves.cpp
  src/view_target.cpp
)
sighthound_target_defaults(sighthound_bt_nodes)
target_link_libraries(sighthound_bt_nodes PUBLIC
  ament_index_cpp::ament_index_cpp
  behaviortree_cpp::behaviortree_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${canopy_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${sighthound_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

# The NervROS mission executor: runs one checked mission at a time on the leaves and macros above.
add_library(sighthound_mission_executor
  src/mission_observer.cpp
  src/nervros_executor.cpp
  src/nervros_mission.cpp
  src/server_fleet.cpp
)
sighthound_target_defaults(sighthound_mission_executor)
target_link_libraries(sighthound_mission_executor PUBLIC
  sighthound_bt_nodes
  sighthound_mission_validation
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${action_msgs_TARGETS}
  ${nervros_interfaces_TARGETS}
)

# --- executables -----------------------------------------------------------

add_executable(sighthound_bt_executor src/sighthound_bt_executor_main.cpp)
sighthound_target_defaults(sighthound_bt_executor)
target_link_libraries(sighthound_bt_executor PUBLIC sighthound_bt_nodes sighthound_mission_validation)

add_executable(nervros_executor src/nervros_executor_main.cpp)
sighthound_target_defaults(nervros_executor)
target_link_libraries(nervros_executor PUBLIC sighthound_mission_executor)

# Regenerates the checked-in Groot2 palette. Not run by the build; test_node_model catches drift.
add_executable(sighthound_bt_node_model src/sighthound_bt_node_model_main.cpp)
sighthound_target_defaults(sighthound_bt_node_model)
target_link_libraries(sighthound_bt_node_model PUBLIC sighthound_bt_nodes)

# --- install ---------------------------------------------------------------

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch trees DESTINATION share/${PROJECT_NAME})
install(TARGETS sighthound_bt_nodes sighthound_mission_validation sighthound_mission_executor
  EXPORT export_${PROJECT_NAME} DESTINATION lib)
install(TARGETS sighthound_bt_executor nervros_executor sighthound_bt_node_model
  DESTINATION lib/${PROJECT_NAME})

# --- tests -----------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)

  # Every shipped tree parses against the registered leaves and the library's macros.
  ament_add_gmock(test_tree_loads test/test_tree_loads.cpp)
  target_link_libraries(test_tree_loads sighthound_bt_nodes sighthound_mission_validation)
  target_compile_definitions(test_tree_loads PRIVATE
    SIGHTHOUND_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # The action leaf base and SetPosture against a stand-in adapter, WaitForQueues against stand-in
  # detectors.
  ament_add_gmock(test_action_leaf test/test_action_leaf.cpp TIMEOUT 120)
  target_link_libraries(test_action_leaf sighthound_bt_nodes)

  # The words for why Nav2 did not reach a goal. No ROS graph.
  ament_add_gmock(test_navigate_to_pose test/test_navigate_to_pose.cpp)
  target_link_libraries(test_navigate_to_pose sighthound_bt_nodes)

  # Where a view looks on a ladder, and the heading to a point. No ROS.
  ament_add_gmock(test_view_target test/test_view_target.cpp)
  target_link_libraries(test_view_target sighthound_bt_nodes)

  # The checked-in Groot2 palette matches the registered leaves.
  ament_add_gmock(test_node_model test/test_node_model.cpp)
  target_link_libraries(test_node_model sighthound_bt_nodes)
  target_compile_definitions(test_node_model PRIVATE
    SIGHTHOUND_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # What a mission may say: the allowlist, the bounds and the worst case. No ROS.
  ament_add_gmock(test_mission_validator test/test_mission_validator.cpp)
  target_link_libraries(test_mission_validator sighthound_mission_validation)
  target_compile_definitions(test_mission_validator PRIVATE
    SIGHTHOUND_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    SIGHTHOUND_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # The catalog, the macro library and the registered leaves describe one robot.
  ament_add_gmock(test_catalog_drift test/test_catalog_drift.cpp)
  target_link_libraries(test_catalog_drift sighthound_bt_nodes sighthound_mission_validation)
  target_compile_definitions(test_catalog_drift PRIVATE
    SIGHTHOUND_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    SIGHTHOUND_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # What the executor learns from a tree as it ticks. Stand-in leaves, no ROS graph.
  ament_add_gmock(test_mission_observer test/test_mission_observer.cpp)
  target_link_libraries(test_mission_observer sighthound_mission_executor)

  # The executor node against the real catalog and macros: what it serves, refuses, dry-runs and
  # stops. No simulator, but several seconds of DDS discovery.
  ament_add_gmock(test_nervros_executor test/test_nervros_executor.cpp TIMEOUT 300)
  target_link_libraries(test_nervros_executor sighthound_mission_executor)
  target_compile_definitions(test_nervros_executor PRIVATE
    SIGHTHOUND_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    SIGHTHOUND_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")

  # These stand up a ROS graph on one DDS domain and share action names: run in parallel, a goal
  # from one could reach another's server.
  set_tests_properties(
    test_tree_loads test_action_leaf test_node_model test_catalog_drift test_nervros_executor
    PROPERTIES RUN_SERIAL TRUE)

  # ament_cmake_xmllint only globs *.xml, so the Groot2 project file needs its own check.
  find_program(XMLLINT_EXECUTABLE xmllint)
  if(XMLLINT_EXECUTABLE)
    add_test(
      NAME xmllint_btproj_${PROJECT_NAME}
      COMMAND ${XMLLINT_EXECUTABLE} --noout
        "${CMAKE_CURRENT_SOURCE_DIR}/trees/sighthound_orchestration.btproj"
    )
  else()
    message(WARNING "xmllint not found; skipping xmllint_btproj_${PROJECT_NAME}")
  endif()

  sighthound_add_lint_tests()
endif()

# --- export ----------------------------------------------------------------

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()
