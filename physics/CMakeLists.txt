add_library(fts_physics STATIC src/time_frames.cpp src/ephemeris.cpp src/gravity.cpp src/atmosphere.cpp src/forces.cpp src/elements.cpp src/dop853.cpp src/orbit_mission.cpp src/scenario_json.cpp src/results_csv.cpp)
target_include_directories(fts_physics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fts_physics PUBLIC cxx_std_20)
if(MSVC)
  target_compile_options(fts_physics PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_physics PRIVATE -Wall -Wextra)
endif()
target_link_libraries(fts_physics PUBLIC nlohmann_json::nlohmann_json
  PRIVATE nrlmsise00)

# The rocket ascent libraries (physics/rocket/), for the experiments and the app.
if(FTS_BUILD_EXPERIMENTS OR FTS_BUILD_APP)
  add_subdirectory(rocket)
endif()
