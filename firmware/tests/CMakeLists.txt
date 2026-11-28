rso_add_gtest(rso_fw_core_tests
  SOURCES
    test_time.cpp
    test_encoder.cpp
    test_vel_estimator.cpp
    test_pid.cpp
    test_slew.cpp
    test_wheel.cpp
    test_fake_hal.cpp
  LIBS rso_fw_core rso_hal_fake)
