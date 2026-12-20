# Real-data validation programs (docs/superpowers/specs/2026-12-20-real-data-validation-design.md).
# Built only with -DFTS_BUILD_EXPERIMENTS=ON. See README.md in this folder.
add_executable(fts_validate_orbit orbit_lageos/fts_validate_orbit.cpp)
target_link_libraries(fts_validate_orbit PRIVATE fts_physics)
target_compile_definitions(fts_validate_orbit PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
if(MSVC)
  target_compile_options(fts_validate_orbit PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_validate_orbit PRIVATE -Wall -Wextra)
endif()

add_executable(fts_validate_ascent ascent_as512/fts_validate_ascent.cpp)
target_link_libraries(fts_validate_ascent PRIVATE fts_d4_guidance)
target_compile_definitions(fts_validate_ascent PRIVATE FTS_DATA_DIR="${PROJECT_SOURCE_DIR}/data")
if(MSVC)
  target_compile_options(fts_validate_ascent PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_validate_ascent PRIVATE -Wall -Wextra)
endif()
