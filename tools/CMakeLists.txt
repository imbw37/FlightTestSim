add_executable(fts_orbit fts_orbit.cpp)
target_link_libraries(fts_orbit PRIVATE fts_physics)
if(MSVC)
  target_compile_options(fts_orbit PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_orbit PRIVATE -Wall -Wextra)
endif()
# Put data/ next to the executable so the default --data works.
add_custom_command(TARGET fts_orbit POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${PROJECT_SOURCE_DIR}/data $<TARGET_FILE_DIR:fts_orbit>/data)
