# Prefer system packages; fall back to FetchContent (e.g. Windows CI).
include(FetchContent)

find_package(doctest 2.4.11 CONFIG QUIET)
if(NOT doctest_FOUND)
  FetchContent_Declare(doctest
    GIT_REPOSITORY https://github.com/doctest/doctest
    GIT_TAG v2.4.11)
  FetchContent_MakeAvailable(doctest)
endif()

find_package(nlohmann_json 3.11.3 CONFIG QUIET)
if(NOT nlohmann_json_FOUND)
  FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json
    GIT_TAG v3.11.3)
  FetchContent_MakeAvailable(nlohmann_json)
endif()
