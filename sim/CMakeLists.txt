# fts_sim: screen-independent computation of the demo prototype (plan 3).
# Add sources to FTS_SIM_SOURCES and test files to FTS_SIM_TEST_SOURCES.
set(FTS_SIM_SOURCES
  src/world_config.cpp
  src/input_check.cpp
  src/ascent.cpp
  src/mission.cpp
  src/result_summary.cpp
  src/result_csv.cpp
  src/settings_json.cpp
  src/app_logic.cpp
  src/playback.cpp
  src/readouts.cpp)
set(FTS_SIM_TEST_SOURCES
  tests/test_main.cpp
  tests/test_mission.cpp
  tests/test_result.cpp
  tests/test_app_logic.cpp
  tests/test_playback.cpp
  tests/test_readouts.cpp
  tests/test_settings.cpp
  tests/test_ui_text.cpp
  tests/test_planner_states.cpp)

add_library(fts_sim STATIC ${FTS_SIM_SOURCES})
target_include_directories(fts_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fts_sim PUBLIC cxx_std_20)
target_link_libraries(fts_sim PUBLIC fts_d4_guidance fts_d3_control fts_d2_aero fts_physics)

find_package(Threads REQUIRED)  # the mission tests run run_mission on a std::thread
add_executable(fts_sim_tests ${FTS_SIM_TEST_SOURCES})
target_link_libraries(fts_sim_tests PRIVATE fts_sim doctest::doctest Threads::Threads)
target_compile_definitions(fts_sim_tests PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data"
                                                FTS_SOURCE_DIR="${PROJECT_SOURCE_DIR}")  # test_ui_text.cpp

foreach(t fts_sim fts_sim_tests)
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endif()
endforeach()

add_test(NAME app_fast COMMAND fts_sim_tests -tse=slow)
add_test(NAME app_slow COMMAND fts_sim_tests -ts=slow)
