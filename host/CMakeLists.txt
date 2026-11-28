# ROS-free host libraries (C++20): kinematics/odometry, command arbitration + protective field,
# firmware transport client, safety supervisor. ROS 2 nodes wrap these (ros_ws/, stage 11).
add_library(rso_host STATIC
  src/arbiter.cpp
  src/kinematics.cpp
  src/mission.cpp
  src/supervisor.cpp
  src/transport_client.cpp)
target_include_directories(rso_host PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rso_host PUBLIC rso_proto rso_fw_core)
rso_strict_policy(rso_host)

if(RSO_BUILD_TESTS)
  rso_add_gtest(rso_host_tests
    SOURCES tests/test_kinematics.cpp tests/test_arbiter.cpp tests/test_supervisor.cpp
            tests/test_transport_client.cpp tests/test_mission.cpp
    LIBS rso_host rso_hal_fake)
endif()
