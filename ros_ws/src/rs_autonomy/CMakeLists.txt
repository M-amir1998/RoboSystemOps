cmake_minimum_required(VERSION 3.16)
project(rs_autonomy LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rs_interfaces REQUIRED)

# The ROS-free host libraries are built from the repository sources (single source of truth):
# these nodes run the same supervisor, arbiter and mission manager as the host SIL.
get_filename_component(RSO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(RSO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(RSO_BUILD_SIL_APP OFF CACHE BOOL "" FORCE)
set(RSO_WERROR ON CACHE BOOL "")
set(RSO_FETCHCONTENT_DIR "${CMAKE_BINARY_DIR}/_fc")
list(APPEND CMAKE_MODULE_PATH "${RSO_ROOT}/cmake")
include(RsoCompilerPolicy)
add_subdirectory(${RSO_ROOT}/protocol ${CMAKE_BINARY_DIR}/rso/protocol)
add_subdirectory(${RSO_ROOT}/firmware ${CMAKE_BINARY_DIR}/rso/firmware)
add_subdirectory(${RSO_ROOT}/host ${CMAKE_BINARY_DIR}/rso/host)

add_executable(rso_safety_node src/safety_node.cpp)
target_link_libraries(rso_safety_node PRIVATE
  rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${rs_interfaces_TARGETS} rso_host)

add_executable(rso_mission_node src/mission_node.cpp)
target_link_libraries(rso_mission_node PRIVATE
  rclcpp::rclcpp rclcpp_action::rclcpp_action ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS}
  tf2::tf2 tf2_ros::tf2_ros ${rs_interfaces_TARGETS} rso_host)

foreach(t rso_safety_node rso_mission_node)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -Werror)
endforeach()
install(TARGETS rso_safety_node rso_mission_node DESTINATION lib/${PROJECT_NAME})
ament_package()
