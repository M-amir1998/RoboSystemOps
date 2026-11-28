# GoogleTest, pinned by version and SHA-256. Resolution order:
#   1. an installed GTest package (e.g. libgtest-dev on Ubuntu) when RSO_USE_SYSTEM_GTEST=ON;
#   2. the archive cached under .cache/downloads (offline after first provisioning);
#   3. the official GitHub release URL.
# Sources are unpacked under .cache/fetchcontent, which is shared by every build tree.
option(RSO_USE_SYSTEM_GTEST "Prefer an installed GTest package" OFF)

set(RSO_GTEST_VERSION 1.17.0)
set(RSO_GTEST_SHA256 65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c)
set(_rso_gtest_cached
    "${CMAKE_CURRENT_LIST_DIR}/../.cache/downloads/googletest-${RSO_GTEST_VERSION}/googletest-${RSO_GTEST_VERSION}.tar.gz")
set(_rso_gtest_url
    "https://github.com/google/googletest/releases/download/v${RSO_GTEST_VERSION}/googletest-${RSO_GTEST_VERSION}.tar.gz")

if(RSO_USE_SYSTEM_GTEST)
  find_package(GTest CONFIG REQUIRED)
else()
  include(FetchContent)
  if(DEFINED RSO_FETCHCONTENT_DIR)  # e.g. out-of-tree builds from a read-only source mount
    set(FETCHCONTENT_BASE_DIR "${RSO_FETCHCONTENT_DIR}")
  elseif(NOT DEFINED FETCHCONTENT_BASE_DIR OR FETCHCONTENT_BASE_DIR STREQUAL "${CMAKE_BINARY_DIR}/_deps")
    set(FETCHCONTENT_BASE_DIR "${PROJECT_SOURCE_DIR}/.cache/fetchcontent/${CMAKE_CXX_COMPILER_ID}")
  endif()
  if(EXISTS "${_rso_gtest_cached}")
    set(_rso_gtest_src "${_rso_gtest_cached}")
  else()
    set(_rso_gtest_src "${_rso_gtest_url}")
  endif()
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)  # match the MSVC dynamic CRT
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(googletest
    URL "${_rso_gtest_src}"
    URL_HASH SHA256=${RSO_GTEST_SHA256}
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(googletest)
endif()

include(GoogleTest)

# rso_add_gtest(<name> SOURCES ... LIBS ...)
function(rso_add_gtest name)
  cmake_parse_arguments(ARG "" "" "SOURCES;LIBS" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE ${ARG_LIBS} GTest::gtest_main)
  rso_apply_policy(${name})
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 30 PROPERTIES TIMEOUT 60)
endfunction()
