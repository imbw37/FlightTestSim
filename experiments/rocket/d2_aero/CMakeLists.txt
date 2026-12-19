# D2 aerodynamic model experiment (plan 2, decision 0005). Built only with
# -DFTS_BUILD_EXPERIMENTS=ON; see MODEL.md and RESULTS.md in this folder.
add_library(fts_d2_aero STATIC aero_model.cpp taylor_maccoll.cpp)
target_include_directories(fts_d2_aero PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d2_aero PUBLIC cxx_std_20)

set(_targets fts_d2_aero)
if(FTS_BUILD_EXPERIMENTS)
  add_executable(d2_aero d2_main.cpp)
  target_link_libraries(d2_aero PRIVATE fts_d2_aero)
  # Default output stays in the build tree; pass experiments/rocket/d2_aero/results explicitly
  # to regenerate the committed files.
  target_compile_definitions(d2_aero PRIVATE D2_RESULTS_DIR="${CMAKE_CURRENT_BINARY_DIR}/results")
  list(APPEND _targets d2_aero)
endif()

foreach(t ${_targets})
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endif()
endforeach()
