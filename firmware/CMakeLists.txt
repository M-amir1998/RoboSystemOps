# Portable firmware: C11 core (no OS, no ROS, no allocation) + HAL interface + fake HAL.
add_library(rso_hal_api INTERFACE)
target_include_directories(rso_hal_api INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/hal/include)

add_library(rso_fw_core STATIC
  core/src/encoder.c
  core/src/firmware.c
  core/src/pid.c
  core/src/slew.c
  core/src/txq.c
  core/src/vel_estimator.c
  core/src/wheel.c)
target_include_directories(rso_fw_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_link_libraries(rso_fw_core PUBLIC rso_hal_api rso_proto)
if(UNIX)  # libm is separate only on Unix-like hosts
  target_link_libraries(rso_fw_core PUBLIC m)
endif()
rso_firmware_policy(rso_fw_core)

add_library(rso_hal_fake STATIC hal/fake/src/fake_hal.c)
target_include_directories(rso_hal_fake PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/hal/fake/include)
target_link_libraries(rso_hal_fake PUBLIC rso_hal_api)
rso_strict_policy(rso_hal_fake)

if(RSO_BUILD_TESTS)
  add_subdirectory(tests)
endif()
