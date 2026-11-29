cmake_minimum_required(VERSION 3.22)
project(sighthound_description)

find_package(ament_cmake REQUIRED)

# meshes/ comes from scripts/fetch_robot.sh (not committed): installed when it is there.
install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_profile test/test_profile.py)
  ament_add_pytest_test(test_launch test/test_launch.py)
endif()

ament_package()
