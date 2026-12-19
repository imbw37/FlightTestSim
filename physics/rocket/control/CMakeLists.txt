# The 6DOF flight: vehicle and mass model, distributed aerodynamics, equations of motion,
# attitude control, disturbances and events (decision 0006; experiment and its documents:
# experiments/rocket/d3_control/).
add_library(fts_d3_control STATIC
  vehicle.cpp mass_model.cpp quadrature.cpp eom.cpp report.cpp aero_dist.cpp world.cpp
  controller.cpp margins.cpp gust.cpp command.cpp flight.cpp decided_config.cpp)
target_include_directories(fts_d3_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d3_control PUBLIC cxx_std_20)
target_link_libraries(fts_d3_control PUBLIC fts_physics fts_d2_aero)
if(MSVC)
  target_compile_options(fts_d3_control PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_d3_control PRIVATE -Wall -Wextra)
endif()
