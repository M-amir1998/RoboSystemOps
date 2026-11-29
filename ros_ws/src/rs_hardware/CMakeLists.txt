cmake_minimum_required(VERSION 3.16)
project(rs_hardware LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)  # static repo libraries go into a shared plugin

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rs_interfaces REQUIRED)

# The ROS-free portable code is built from the repository sources (single source of truth).
get_filename_component(RSO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(RSO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(RSO_BUILD_SIL_APP OFF CACHE BOOL "" FORCE)
set(RSO_WERROR ON CACHE BOOL "")
set(RSO_FETCHCONTENT_DIR "${CMAKE_BINARY_DIR}/_fc")
list(APPEND CMAKE_MODULE_PATH "${RSO_ROOT}/cmake")
include(RsoCompilerPolicy)
include(RsoJson)
add_subdirectory(${RSO_ROOT}/protocol ${CMAKE_BINARY_DIR}/rso/protocol)
add_subdirectory(${RSO_ROOT}/firmware ${CMAKE_BINARY_DIR}/rso/firmware)
add_subdirectory(${RSO_ROOT}/host ${CMAKE_BINARY_DIR}/rso/host)
add_subdirectory(${RSO_ROOT}/sim ${CMAKE_BINARY_DIR}/rso/sim)

add_library(rs_hardware SHARED src/sil_system.cpp)
target_include_directories(rs_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(rs_hardware PUBLIC
  hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS} ${diagnostic_msgs_TARGETS} ${rs_interfaces_TARGETS}
  PRIVATE rso_sil_core rso_sim rso_host rso_fw_core rso_proto)
target_compile_options(rs_hardware PRIVATE -Wall -Wextra -Wpedantic)

pluginlib_export_plugin_description_file(hardware_interface rs_hardware_plugins.xml)
install(TARGETS rs_hardware LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_libraries(rs_hardware)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
