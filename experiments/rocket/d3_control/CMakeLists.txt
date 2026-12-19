# D3 attitude-control experiment (plan 2, decision 0006). Built only with -DFTS_BUILD_EXPERIMENTS=ON;
# see SPEC.md and RESULTS.md in this folder. The flight and the controller are the library
# fts_d3_control in physics/rocket/control/; d3_main.cpp and tests_*.cpp are the experiment program.
add_executable(d3_control d3_main.cpp experiment.cpp flights.cpp tests_mass_eom.cpp tests_aero.cpp
  tests_control.cpp)
target_link_libraries(d3_control PRIVATE fts_d3_control)
# Default output stays in the build tree; pass experiments/rocket/d3_control/results
# explicitly to regenerate the committed files.
target_compile_definitions(d3_control PRIVATE
  D3_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results"
  FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
if(MSVC)
  target_compile_options(d3_control PRIVATE /W4 /utf-8)
else()
  target_compile_options(d3_control PRIVATE -Wall -Wextra)
endif()
