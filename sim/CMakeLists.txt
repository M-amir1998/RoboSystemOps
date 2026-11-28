# Deterministic CPU-only simulation: wheel/motor plant, PRNG, metrics. No ROS.
add_library(rso_sim STATIC
  src/wheel_motor.cpp
  src/step_metrics.cpp)
target_include_directories(rso_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
rso_strict_policy(rso_sim)

if(RSO_BUILD_TESTS)
  rso_add_gtest(rso_sim_tests
    SOURCES tests/test_prng.cpp tests/test_wheel_motor.cpp tests/test_wheel_closed_loop.cpp
    LIBS rso_sim rso_fw_core)
endif()
