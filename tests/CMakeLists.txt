add_executable(fts_tests test_main.cpp test_vec3.cpp test_time_frames.cpp test_ephemeris.cpp test_gravity.cpp test_atmosphere.cpp test_forces.cpp test_elements.cpp test_dop853.cpp test_orbit_mission.cpp test_scenario_json.cpp test_results_csv.cpp)
target_compile_definitions(fts_tests PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data"
  FTS_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data")
target_link_libraries(fts_tests PRIVATE fts_physics nrlmsise00 doctest::doctest)
if(MSVC)
  target_compile_options(fts_tests PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_tests PRIVATE -Wall -Wextra)
endif()

add_test(NAME fast COMMAND fts_tests -tse=slow)
add_test(NAME slow COMMAND fts_tests -ts=slow)

add_test(NAME cli_smoke
  COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:fts_orbit>
    -DSCENARIO=${CMAKE_CURRENT_SOURCE_DIR}/data/scenario_1day.json
    -DOUT=${CMAKE_BINARY_DIR}/cli_out
    -DDATA=${PROJECT_SOURCE_DIR}/data
    -P ${CMAKE_CURRENT_SOURCE_DIR}/check_cli_output.cmake)

add_test(NAME cli_bad_out
  COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:fts_orbit>
    -DSCENARIO=${CMAKE_CURRENT_SOURCE_DIR}/data/scenario_long.json
    -DDATA=${PROJECT_SOURCE_DIR}/data
    -DBLOCKER=${CMAKE_BINARY_DIR}/cli_out_file.txt
    -P ${CMAKE_CURRENT_SOURCE_DIR}/check_cli_bad_out.cmake)
