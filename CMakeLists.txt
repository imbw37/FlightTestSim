cmake_minimum_required(VERSION 3.20)
project(FlightTestSim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(FTS_BUILD_EXPERIMENTS "Build experiment programs under experiments/ (not part of CI)" OFF)
option(FTS_BUILD_APP "Build the demo prototype: d2/d3 libraries, fts_sim and the app" OFF)

# The app's exe must run without a separately installed VC++ redistributable: with
# FTS_BUILD_APP every target (ours and the fetched ones, see cmake/AppDependencies.cmake)
# links the static MSVC runtime. Set before any target is created; the default build keeps /MD.
if(FTS_BUILD_APP AND MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Dependencies)

enable_testing()
add_subdirectory(third_party/nrlmsise00)
add_subdirectory(physics)
add_subdirectory(tools)
add_subdirectory(tests)

# The rocket libraries are in physics/rocket/ (built with FTS_BUILD_EXPERIMENTS or FTS_BUILD_APP);
# the experiment programs of plan 2 only with FTS_BUILD_EXPERIMENTS.
if(FTS_BUILD_EXPERIMENTS)
  add_subdirectory(experiments/rocket)
  add_subdirectory(experiments/validation)
endif()
if(FTS_BUILD_APP)
  add_subdirectory(sim)
  add_subdirectory(app)
endif()
