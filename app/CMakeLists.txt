# FlightTestSim: the demo prototype app (raylib window, Dear ImGui screens). Built with
# FTS_BUILD_APP. Screen-independent logic lives in fts_sim (sim/) and is tested there.
include(AppDependencies)

add_executable(FlightTestSim
  main.cpp
  app_state.cpp
  ui_common.cpp
  ui_setup.cpp
  ui_progress.cpp
  paths.cpp)
target_link_libraries(FlightTestSim PRIVATE fts_sim fts_rlimgui fts_implot fts_imgui raylib)
if(MSVC)
  target_compile_options(FlightTestSim PRIVATE /W4 /utf-8)
else()
  target_compile_options(FlightTestSim PRIVATE -Wall -Wextra)
endif()
