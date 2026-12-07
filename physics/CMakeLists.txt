# Header-only for now (INTERFACE). When the first .cpp lands in physics/src/,
# change INTERFACE to STATIC, add the sources, and switch the two
# target_* keywords below from INTERFACE to PUBLIC/PRIVATE.
add_library(fts_physics INTERFACE)
target_include_directories(fts_physics INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fts_physics INTERFACE cxx_std_20)
