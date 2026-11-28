# nlohmann/json, pinned by version and SHA-256 (used only by the SIL scenario runner, never by
# firmware or the host safety libraries). Same resolution order as GoogleTest: installed package
# (RSO_USE_SYSTEM_JSON=ON), then the archive cached under .cache/downloads, then the release URL.
option(RSO_USE_SYSTEM_JSON "Prefer an installed nlohmann_json package" OFF)

set(RSO_JSON_VERSION 3.12.0)
set(RSO_JSON_SHA256 42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa)
set(_rso_json_cached "${CMAKE_CURRENT_LIST_DIR}/../.cache/downloads/nlohmann_json-${RSO_JSON_VERSION}/json.tar.xz")
set(_rso_json_url "https://github.com/nlohmann/json/releases/download/v${RSO_JSON_VERSION}/json.tar.xz")

if(RSO_USE_SYSTEM_JSON)
  find_package(nlohmann_json 3.11 CONFIG REQUIRED)
else()
  include(FetchContent)
  if(DEFINED RSO_FETCHCONTENT_DIR)  # e.g. out-of-tree builds from a read-only source mount
    set(FETCHCONTENT_BASE_DIR "${RSO_FETCHCONTENT_DIR}")
  elseif(NOT DEFINED FETCHCONTENT_BASE_DIR OR FETCHCONTENT_BASE_DIR STREQUAL "${CMAKE_BINARY_DIR}/_deps")
    set(FETCHCONTENT_BASE_DIR "${PROJECT_SOURCE_DIR}/.cache/fetchcontent/${CMAKE_CXX_COMPILER_ID}")
  endif()
  if(EXISTS "${_rso_json_cached}")
    set(_rso_json_src "${_rso_json_cached}")
  else()
    set(_rso_json_src "${_rso_json_url}")
  endif()
  set(JSON_BuildTests OFF CACHE INTERNAL "")
  set(JSON_Install OFF CACHE INTERNAL "")
  FetchContent_Declare(nlohmann_json
    URL "${_rso_json_src}"
    URL_HASH SHA256=${RSO_JSON_SHA256}
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(nlohmann_json)
endif()
