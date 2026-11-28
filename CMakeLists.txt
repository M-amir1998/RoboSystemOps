# RoboSystemOps portable host build: firmware core, wire protocol, ROS-free host libraries,
# deterministic SIL. No ROS dependency. ROS 2 packages live in ros_ws/ and are built by colcon.
cmake_minimum_required(VERSION 3.21)
project(RoboSystemOps VERSION 0.1.0 LANGUAGES C CXX)

option(RSO_BUILD_TESTS "Build unit and integration tests" ON)
option(RSO_WERROR "Treat warnings as errors for project targets" ON)
option(RSO_SANITIZE "Enable AddressSanitizer (+UBSan where supported)" OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(RsoCompilerPolicy)

if(RSO_BUILD_TESTS)
  enable_testing()
  include(RsoGoogleTest)
endif()
include(RsoJson)  # SIL scenario runner only

add_subdirectory(protocol)
add_subdirectory(firmware)
add_subdirectory(host)
add_subdirectory(sim)
