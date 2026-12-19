# D3 attitude-control experiment (plan 2, decision 0006 candidate). Library built with
# FTS_BUILD_EXPERIMENTS or FTS_BUILD_APP; the experiment program only with -DFTS_BUILD_EXPERIMENTS=ON; see SPEC.md and RESULTS.md in this folder.
# Reusable parts (mass model, distributed aero, equations of motion, controller, mission)
# are a library; d3_main.cpp and tests_*.cpp are the experiment program.
add_library(fts_d3_control STATIC
  vehicle.cpp mass_model.cpp quadrature.cpp eom.cpp report.cpp aero_dist.cpp world.cpp
  controller.cpp margins.cpp gust.cpp command.cpp flight.cpp decided_config.cpp)
target_include_directories(fts_d3_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d3_control PUBLIC cxx_std_20)
target_link_libraries(fts_d3_control PUBLIC fts_physics fts_d2_aero)

set(_targets fts_d3_control)
if(FTS_BUILD_EXPERIMENTS)
  add_executable(d3_control d3_main.cpp experiment.cpp flights.cpp tests_mass_eom.cpp tests_aero.cpp
    tests_control.cpp)
  target_link_libraries(d3_control PRIVATE fts_d3_control)
  # Default output stays in the build tree; pass experiments/rocket/d3_control/results
  # explicitly to regenerate the committed files.
  target_compile_definitions(d3_control PRIVATE
    D3_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results"
    FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
  list(APPEND _targets d3_control)
endif()

foreach(t ${_targets})
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endif()
endforeach()
