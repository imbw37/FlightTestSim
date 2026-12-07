add_executable(fts_tests test_main.cpp test_vec3.cpp test_time_frames.cpp test_ephemeris.cpp test_gravity.cpp test_atmosphere.cpp test_forces.cpp test_elements.cpp test_dop853.cpp test_orbit_mission.cpp)
target_compile_definitions(fts_tests PRIVATE FTS_DATA_DIR="${CMAKE_SOURCE_DIR}/data"
  FTS_TEST_DATA_DIR="${CMAKE_SOURCE_DIR}/tests/data")
target_link_libraries(fts_tests PRIVATE fts_physics doctest::doctest)
if(MSVC)
  target_compile_options(fts_tests PRIVATE /W4)
else()
  target_compile_options(fts_tests PRIVATE -Wall -Wextra)
endif()

add_test(NAME fast COMMAND fts_tests -tse=slow)
add_test(NAME slow COMMAND fts_tests -ts=slow)
