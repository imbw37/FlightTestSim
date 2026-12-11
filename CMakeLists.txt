cmake_minimum_required(VERSION 3.20)
project(FlightTestSim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Dependencies)

enable_testing()
add_subdirectory(third_party/nrlmsise00)
add_subdirectory(physics)
add_subdirectory(tools)
add_subdirectory(tests)

option(FTS_BUILD_EXPERIMENTS "Build experiment programs under experiments/ (not part of CI)" OFF)
option(FTS_BUILD_APP "Build the demo prototype: d2/d3 libraries, fts_sim and the app" OFF)
# Libraries fts_d2_aero / fts_d3_control are shared; experiment executables only with
# FTS_BUILD_EXPERIMENTS (see experiments/rocket/*/CMakeLists.txt).
if(FTS_BUILD_EXPERIMENTS OR FTS_BUILD_APP)
  add_subdirectory(experiments/rocket)
endif()
if(FTS_BUILD_APP)
  add_subdirectory(sim)
  add_subdirectory(app)
endif()
