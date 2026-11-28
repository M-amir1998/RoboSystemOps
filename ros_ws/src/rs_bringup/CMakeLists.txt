cmake_minimum_required(VERSION 3.16)
project(rs_bringup NONE)
find_package(ament_cmake REQUIRED)

get_filename_component(RSO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})
# Scenario/world definitions are single-sourced in the repository root.
install(DIRECTORY ${RSO_ROOT}/scenarios/ DESTINATION share/${PROJECT_NAME}/scenarios)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sil_drive.py TIMEOUT 180)
  add_launch_test(test/test_nav_goal.py TIMEOUT 300)
  add_launch_test(test/test_mock_bringup.py TIMEOUT 120)
  add_launch_test(test/test_mission_e2e.py TIMEOUT 420)
endif()
ament_package()
