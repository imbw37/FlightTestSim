# fts_sim: screen-independent computation of the demo prototype (plan 3).
# Add sources to FTS_SIM_SOURCES and test files to FTS_SIM_TEST_SOURCES.
set(FTS_SIM_SOURCES
  src/provisional.cpp
  src/temp_guidance.cpp
  src/mission.cpp)
set(FTS_SIM_TEST_SOURCES
  tests/test_main.cpp
  tests/test_provisional.cpp
  tests/test_temp_guidance.cpp
  tests/test_mission.cpp
  tests/test_ranges.cpp)

add_library(fts_sim STATIC ${FTS_SIM_SOURCES})
target_include_directories(fts_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fts_sim PUBLIC cxx_std_20)
target_link_libraries(fts_sim PUBLIC fts_d3_control fts_d2_aero fts_physics)

find_package(Threads REQUIRED)  # the mission tests run run_mission on a std::thread
add_executable(fts_sim_tests ${FTS_SIM_TEST_SOURCES})
target_link_libraries(fts_sim_tests PRIVATE fts_sim doctest::doctest Threads::Threads)
target_include_directories(fts_sim_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)  # range_math.hpp
target_compile_definitions(fts_sim_tests PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")

foreach(t fts_sim fts_sim_tests)
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endif()
endforeach()

add_test(NAME app_fast COMMAND fts_sim_tests -tse=slow)
add_test(NAME app_slow COMMAND fts_sim_tests -ts=slow)

# Measurement tool of the target range table (plan Task 5); run once, output committed as
# src/ranges_table.inc.
add_executable(fts_make_ranges tools/make_ranges.cpp)
target_link_libraries(fts_make_ranges PRIVATE fts_sim)
target_include_directories(fts_make_ranges PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)
target_compile_definitions(fts_make_ranges PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data"
                                                   FTS_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
if(MSVC)
  target_compile_options(fts_make_ranges PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_make_ranges PRIVATE -Wall -Wextra)
endif()
