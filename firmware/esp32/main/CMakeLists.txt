# The portable firmware core and wire protocol are compiled from the repository sources: the
# same C11 code the host tests, the host SIL and the ROS SIL backend run.
set(RSO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../..")
set(core_srcs
  ${RSO_ROOT}/firmware/core/src/encoder.c
  ${RSO_ROOT}/firmware/core/src/firmware.c
  ${RSO_ROOT}/firmware/core/src/pid.c
  ${RSO_ROOT}/firmware/core/src/slew.c
  ${RSO_ROOT}/firmware/core/src/txq.c
  ${RSO_ROOT}/firmware/core/src/vel_estimator.c
  ${RSO_ROOT}/firmware/core/src/wheel.c
  ${RSO_ROOT}/protocol/src/cobs.c
  ${RSO_ROOT}/protocol/src/crc32c.c
  ${RSO_ROOT}/protocol/src/messages.c
  ${RSO_ROOT}/protocol/src/wire.c)
idf_component_register(
  SRCS app_main.c esp32_hal.c ${core_srcs}
  INCLUDE_DIRS .
               ${RSO_ROOT}/firmware/core/include
               ${RSO_ROOT}/firmware/hal/include
               ${RSO_ROOT}/protocol/include
  REQUIRES esp_driver_pcnt esp_driver_mcpwm esp_driver_uart esp_driver_gpio esp_adc esp_timer
           esp_hw_support)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
