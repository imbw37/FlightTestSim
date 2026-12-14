# D4 automatic-guidance experiment (plan 2, decision 0007 candidate). Library built with
# FTS_BUILD_EXPERIMENTS or FTS_BUILD_APP; the experiment program only with
# -DFTS_BUILD_EXPERIMENTS=ON; see SPEC.md in this folder.
# The guidance (orbit, thrust integrals, PEG, guidance logic, planner) is a library shared by
# the 3DOF planner and the 6DOF flight; d4_main.cpp and tests_d4.cpp are the experiment program.
add_library(fts_d4_guidance STATIC
  orbit.cpp thrust_integrals.cpp environment.cpp azimuth.cpp peg.cpp guidance.cpp planner.cpp
  guided_flight.cpp)
target_include_directories(fts_d4_guidance PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d4_guidance PUBLIC cxx_std_20)
target_link_libraries(fts_d4_guidance PUBLIC fts_d3_control)

set(_targets fts_d4_guidance)
if(FTS_BUILD_EXPERIMENTS)
  # experiment.cpp of D3 provides base_config() (decision 0006 values) for the 6DOF flights.
  add_executable(d4_guidance d4_main.cpp missions.cpp tests_d4.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../d3_control/experiment.cpp)
  target_link_libraries(d4_guidance PRIVATE fts_d4_guidance)
  target_compile_definitions(d4_guidance PRIVATE
    D4_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results"
    FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
  list(APPEND _targets d4_guidance)
endif()

foreach(t ${_targets})
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endif()
endforeach()
