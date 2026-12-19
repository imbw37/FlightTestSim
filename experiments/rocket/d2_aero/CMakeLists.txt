# D2 aerodynamic model experiment (plan 2, decision 0005). Built only with
# -DFTS_BUILD_EXPERIMENTS=ON; see MODEL.md and RESULTS.md in this folder. The model itself is the
# library fts_d2_aero in physics/rocket/aero/.
add_executable(d2_aero d2_main.cpp)
target_link_libraries(d2_aero PRIVATE fts_d2_aero)
# Default output stays in the build tree; pass experiments/rocket/d2_aero/results explicitly
# to regenerate the committed files.
target_compile_definitions(d2_aero PRIVATE D2_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results")
if(MSVC)
  target_compile_options(d2_aero PRIVATE /W4 /utf-8)
else()
  target_compile_options(d2_aero PRIVATE -Wall -Wextra)
endif()
