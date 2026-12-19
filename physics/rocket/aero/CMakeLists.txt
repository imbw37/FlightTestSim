# Aerodynamic coefficients from the vehicle's shape (decision 0005; experiment and its documents:
# experiments/rocket/d2_aero/).
add_library(fts_d2_aero STATIC aero_model.cpp taylor_maccoll.cpp)
target_include_directories(fts_d2_aero PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d2_aero PUBLIC cxx_std_20)
if(MSVC)
  target_compile_options(fts_d2_aero PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_d2_aero PRIVATE -Wall -Wextra)
endif()
