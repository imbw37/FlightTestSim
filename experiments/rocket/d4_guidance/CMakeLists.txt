# D4 automatic-guidance experiment (plan 2, decision 0007). Built only with
# -DFTS_BUILD_EXPERIMENTS=ON; see SPEC.md and RESULTS.md in this folder. The guidance is the
# library fts_d4_guidance in physics/rocket/guidance/; d4_main.cpp, missions.cpp and tests_d4.cpp
# are the experiment program.
add_executable(d4_guidance d4_main.cpp missions.cpp tests_d4.cpp)
target_link_libraries(d4_guidance PRIVATE fts_d4_guidance)
target_compile_definitions(d4_guidance PRIVATE
  D4_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results"
  FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
if(MSVC)
  target_compile_options(d4_guidance PRIVATE /W4 /utf-8)
else()
  target_compile_options(d4_guidance PRIVATE -Wall -Wextra)
endif()
