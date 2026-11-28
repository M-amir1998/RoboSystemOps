# Deterministic CPU-only simulation. No ROS.
#   rso_sim       plant models, world, faulty link, PRNG, metrics, navigation stand-in
#   rso_sil_core  scenario loading + closed-loop SIL runner (uses nlohmann/json)
#   rso_sil       command-line runner
add_library(rso_sim STATIC
  src/faulty_link.cpp
  src/roadmap_navigator.cpp
  src/robot_plant.cpp
  src/step_metrics.cpp
  src/wheel_motor.cpp
  src/world.cpp)
target_include_directories(rso_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rso_sim PUBLIC rso_host)
rso_strict_policy(rso_sim)

add_library(rso_sil_core STATIC src/scenario.cpp src/sil_runner.cpp)
target_link_libraries(rso_sil_core PUBLIC rso_sim rso_host rso_fw_core PRIVATE nlohmann_json::nlohmann_json)
rso_strict_policy(rso_sil_core)

option(RSO_BUILD_SIL_APP "Build the rso_sil command-line runner" ON)
if(RSO_BUILD_SIL_APP)
  add_executable(rso_sil apps/rso_sil.cpp)
  target_link_libraries(rso_sil PRIVATE rso_sil_core)
  rso_strict_policy(rso_sil)
endif()

if(RSO_BUILD_TESTS)
  rso_add_gtest(rso_sim_tests
    SOURCES tests/test_prng.cpp tests/test_wheel_motor.cpp tests/test_wheel_closed_loop.cpp
            tests/test_world_link.cpp tests/test_navigator.cpp
    LIBS rso_sim rso_fw_core)
endif()
