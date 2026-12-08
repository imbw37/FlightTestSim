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
if(FTS_BUILD_EXPERIMENTS)
  add_subdirectory(experiments/rocket)
endif()
