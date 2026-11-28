# Wire protocol v1 (C11, no OS, no allocation): shared by firmware and host.
add_library(rso_proto STATIC
  src/cobs.c
  src/crc32c.c
  src/messages.c
  src/wire.c)
target_include_directories(rso_proto PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
rso_firmware_policy(rso_proto)

if(RSO_BUILD_TESTS)
  rso_add_gtest(rso_proto_tests
    SOURCES tests/test_crc_cobs.cpp tests/test_wire.cpp tests/test_messages.cpp tests/test_fuzz.cpp
    LIBS rso_proto)
  target_include_directories(rso_proto_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
endif()

# Optional coverage-guided fuzzing (Clang + libFuzzer). Not part of the default build.
option(RSO_FUZZ "Build libFuzzer targets (Clang only)" OFF)
if(RSO_FUZZ)
  if(NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "RSO_FUZZ requires Clang")
  endif()
  # The code under test needs coverage + ASan instrumentation too, otherwise libFuzzer gets no
  # feedback from the decoder (only the harness would be instrumented) and ASan cannot see it.
  target_compile_options(rso_proto PRIVATE -fsanitize=fuzzer-no-link,address)
  add_executable(rso_fuzz_decoder fuzz/fuzz_decoder.c)
  target_link_libraries(rso_fuzz_decoder PRIVATE rso_proto)
  target_compile_options(rso_fuzz_decoder PRIVATE -fsanitize=fuzzer,address)
  target_link_options(rso_fuzz_decoder PRIVATE -fsanitize=fuzzer,address)
endif()
